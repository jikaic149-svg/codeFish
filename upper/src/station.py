"""PC mission state, explicit bench reads, local simulation and bounded capture.

Single-S3 motion uses LoRa first and authenticated Wi-Fi fallback. The legacy HTTP/SPI
management path retains its existing restrictions.
"""
from collections import deque
import csv
from datetime import datetime, timezone
import io
import json
import math
from pathlib import Path
import threading
import time

import device_client
from diagnostics import event
from simulator import Simulator
from motion_model import allocate

LEASE_SECONDS = 3.0
MAX_RECORDS = 30000


def wrap_degrees(value):
    return (float(value)+180.)%360.-180.
FIELDS = ('time', 'source', 'valid', 'battery_v', 'power_pct', 'tail1_deg',
          'tail2_deg', 'left_fin_deg', 'right_fin_deg', 'left_esc_pct',
          'right_esc_pct', 'latency_ms', 'owner', 'safety', 'reason',
          'roll_deg', 'pitch_deg', 'yaw_deg', 'imu_valid', 'imu_age_ms', 'control_route')


def empty_state(source, reason):
    return {'online': False, 'ready': False, 'camera': False, 'checked_at': time.time(),
            'telemetry_source': source, 'reason': reason, 'safety_mode': 'UNKNOWN',
            'owner': 'unknown', 'battery': {'valid': False, 'voltage': None,
            'condition': 'unknown', 'condition_label': '未知'}, 'motion': {},
            'actuators': {}, 'link': {}, 'command': {}}


class Workstation:
    def __init__(self):
        self.guard = threading.RLock()
        self.command_guard = threading.RLock()
        self.mode = 'mission'
        self.host = ''
        self.sim = Simulator('', 0, 'local-simulation')
        self.links = {'lora': True, 'wifi': True, 'spi': True, 'upgrading': False}
        self.owner = 'none'
        self.safety = 'WAIT_COMMAND'
        self.reason = '等待新的有效运动指令'
        self.last_goal = 0.0
        self.recording = False
        self.rows = deque(maxlen=MAX_RECORDS)
        self.dropped = 0
        self.capture_error = ''
        self.last_sample = 0.0
        self.generation = 0
        self.control_source = "lora"
        self.axes = None
        self.sequences = {}
        self.control_generation=0
        self.vision_sessions={}
        self.vision_snapshot=None
        self.manual_epoch=0
        self.heading_reference=None;self.heading_goal=None;self.heading_uptime=None
        self.raw_stream = self.raw_cursor = self.raw_lost = self.raw_dropped = 0
        self.raw_latest = {}
        self.raw_rows = deque(maxlen=MAX_RECORDS)
        self.raw_batch = {}
        self.raw_error = ''

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            time.sleep(.2)
            with self.guard:
                if self.mode == 'simulation':
                    self.sim.tick()
                    self._advance(time.monotonic())
                capture = self.recording and time.monotonic() - self.last_sample >= 1
                if capture:
                    self.last_sample = time.monotonic()
                    generation = self.generation
                    source = 'robotfish_http' if self.mode != 'simulation' and device_client.CLIENT.is_robotfish(self.host) else {'simulation':'simulation','mission':'wifi_spi','bench':'http_spi'}[self.mode]
            if capture:
                try:
                    snapshot = self.read()
                    error = ''
                except device_client.DeviceError as exc:
                    snapshot = empty_state(source, str(exc))
                    error = str(exc)
                with self.guard:
                    if self.recording and generation == self.generation:
                        self.capture_error = error
                        self._append(snapshot)
            self.poll_raw()

    def poll_raw(self):
        with self.guard:
            mode, host, generation = self.mode, self.host, self.generation
            stream, cursor = self.raw_stream, self.raw_cursor
        if mode == 'simulation' or not host:
            return
        if device_client.CLIENT.is_robotfish(host):
            with self.guard:
                self.raw_error = 'RobotFish 无 F405 原始采样；六路驱动目标在实时状态中读取'
            return
        try:
            batch = device_client.CLIENT.telemetry(host, cursor, stream)
        except device_client.DeviceError as error:
            with self.guard:
                if generation == self.generation:
                    self.raw_error = str(error)
            return
        with self.guard:
            if generation != self.generation or host != self.host:
                return
            if batch['stream'] != self.raw_stream or batch['reset']:
                self.raw_latest.clear()
            self.raw_stream, self.raw_cursor = batch['stream'], batch['cursor']
            self.raw_lost += batch['lost']
            self.raw_batch, self.raw_error = batch, ''
            for item in batch['records']:
                self.raw_latest[str(item['kind'])] = item
                if self.recording:
                    if len(self.raw_rows) == MAX_RECORDS:
                        self.raw_dropped += 1
                    self.raw_rows.append(dict(item, stream=batch['stream'], host=host,
                        received_time=datetime.now(timezone.utc).isoformat(timespec='milliseconds')))

    def telemetry(self):
        with self.guard:
            return {'stream': self.raw_stream, 'cursor': self.raw_cursor, 'lost': self.raw_lost,
                    'online': bool(self.raw_batch.get('online')) and not self.raw_error,
                    'overwritten': self.raw_batch.get('overwritten', 0),
                    'source_gaps': self.raw_batch.get('source_gaps', 0),
                    'error': self.raw_error, 'latest': dict(self.raw_latest),
                    'count': len(self.raw_rows), 'dropped': self.raw_dropped,
                    'records': list(self.raw_rows)[-100:]}

    def export_raw(self, format):
        with self.guard:
            rows = list(self.raw_rows)
            lost, dropped = self.raw_lost, self.raw_dropped
            overwritten, source_gaps = self.raw_batch.get('overwritten', 0), self.raw_batch.get('source_gaps', 0)
        if format == 'json':
            return json.dumps({'schema': 1, 'encoding': 'hex', 'lost': lost, 'dropped': dropped,
                'overwritten': overwritten, 'source_gaps': source_gaps,
                'samples': rows}, ensure_ascii=False, indent=2).encode(), 'application/json'
        if format != 'csv':
            raise device_client.DeviceError('仅支持CSV或JSON导出')
        output = io.StringIO(newline='')
        fields = ('received_time', 'host', 'stream', 'sequence', 'source_sequence', 'source_epoch',
                  'sampled_at_ms', 'received_at_ms', 'kind', 'type', 'length', 'valid', 'data')
        writer = csv.DictWriter(output, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)
        return output.getvalue().encode('utf-8-sig'), 'text/csv; charset=utf-8'

    def configure(self, mode, host=''):
        if mode not in ('mission', 'bench', 'simulation'):
            raise device_client.DeviceError('无效工作模式')
        if mode == 'simulation' and not Path(__file__).with_name('motion_model.dll').is_file():
            raise device_client.DeviceError('本交付未包含旧 STM32 离线模型；请选择实物遥测')
        if mode == 'bench' or (mode == 'mission' and host):
            host = device_client.display_host(host)
        with self.command_guard, self.guard:
            if self.recording:
                raise device_client.DeviceError('请先停止数据记录，再切换工作模式或设备')
            self.mode, self.host = mode, host
            self.vision_snapshot=None
            if mode != 'simulation' and device_client.CLIENT.is_robotfish(host):
                self.control_source = 'auto'
            self.raw_stream = self.raw_cursor = self.raw_lost = 0
            self.raw_latest.clear()
            self.raw_batch, self.raw_error = {}, ''
            self.generation += 1
            self.manual_epoch+=1
            if mode == 'simulation':
                self.sim = Simulator('', 0, 'local-simulation')
                self.axes=None;self.control_source='lora';self.sequences.clear();self._revoke_vision()
                self.links = {'lora': True, 'wifi': True, 'spi': True, 'upgrading': False}
                self.owner, self.safety = 'none', 'WAIT_COMMAND'
                self.reason, self.last_goal = '等待新的有效运动指令', 0.0
        return self.read()

    def _neutral(self, surface=False):
        if self.owner!='none' or self.vision_sessions:
            self._revoke_vision()
        self.axes = None
        self.sim.left_esc = self.sim.right_esc = self.sim.power = 0
        self.sim.action = 0
        if not surface:
            self.sim.tail1 = self.sim.tail2 = self.sim.left_fin = self.sim.right_fin = 90.0
        self.owner = 'none'
        self.sim.failsafe = surface

    def _advance(self, now):
        battery_bad = self.sim.battery_state() != 0
        if battery_bad:
            self.safety, self.reason = 'BATTERY_STOP', '电池异常，已停机；恢复后须新指令'
            self._neutral()
        elif self.safety == 'BATTERY_STOP':
            self.safety, self.reason = 'WAIT_COMMAND', '电池恢复，等待新的运动指令'
        elif self.safety == 'RUNNING':
            owner_link = self.links['lora'] if self.owner in ('lora', 'vision') else self.links['wifi'] and self.links['spi']
            if not owner_link or now - self.last_goal >= LEASE_SECONDS:
                self.safety, self.reason = 'SURFACE', '控制目标失效：双桨中立、舵机保持，等待接管'
                self._neutral(surface=True)

    def simulate(self, changes):
        with self.guard:
            if self.mode != 'simulation':
                raise device_client.DeviceError('仅测试模式可注入故障')
            if not isinstance(changes, dict) or set(changes) - {'lora', 'wifi', 'spi', 'upgrading', 'battery'}:
                raise device_client.DeviceError('无效仿真设置')
            for key in ('lora', 'wifi', 'spi', 'upgrading'):
                if key in changes:
                    if not isinstance(changes[key], bool):
                        raise device_client.DeviceError('链路状态须为布尔值')
                    self.links[key] = changes[key]
            if 'battery' in changes:
                if changes['battery'] not in ('none', 'low', 'high', 'unavailable'):
                    raise device_client.DeviceError('无效电池状态')
                self.sim.fault = changes['battery']
                self.sim.battery_mv = {'none': 7400, 'low': 6400, 'high': 8600, 'unavailable': 0}[self.sim.fault]
            self._advance(time.monotonic())
        return self.read()

    def command(self, command, source='lora'):
        if source not in ('lora', 'wifi', 'vision') or not isinstance(command, dict):
            raise device_client.DeviceError('无效指令来源或格式')
        kind = command.get('type')
        if type(kind) is not int:
            raise device_client.DeviceError('无效指令类型')
        limits = {'action': (0, 4), 'mode': (0, 3), 'power': (0, 100), 'strength': (0, 100)} if kind == 1 else {'pitch': (0, 180)} if kind == 3 else None
        if not limits or any(type(command.get(k)) is not int or not a <= command[k] <= b for k, (a, b) in limits.items()):
            raise device_client.DeviceError('运动指令参数超出范围')
        with self.guard:
            if self.mode != 'simulation':
                raise device_client.DeviceError('LoRa运动通道尚未接入，指令未发送；HTTP/SPI管理链禁止运动')
            now = time.monotonic()
            self._advance(now)
            stop = kind == 1 and command['action'] == 0
            if not stop and self.sim.battery_state() != 0:
                raise device_client.DeviceError('电池异常，禁止运动')
            if source in ('lora', 'vision') and not self.links['lora']:
                raise device_client.DeviceError('LoRa已断开，指令未发送')
            if source == 'wifi' and (not self.links['wifi'] or not self.links['spi']):
                raise device_client.DeviceError('2.4G备用通道不可用')
            priority = {'none': 0, 'vision': 1, 'wifi': 2, 'lora': 3}
            if self.safety == 'RUNNING' and priority[source] < priority[self.owner]:
                raise device_client.DeviceError('更高优先级控制正在生效，本指令未接管')
            if not stop:
                if source == 'wifi' and self.links['lora']:
                    raise device_client.DeviceError('LoRa链路正常，2.4G仅在LoRa失联后接管')
                if self.safety != 'RUNNING' and (self.links['upgrading'] or not self.links['spi']):
                    raise device_client.DeviceError('升级中或SPI断链，禁止从停止状态启动')
                if kind == 3 and self.safety != 'RUNNING':
                    raise device_client.DeviceError('俯仰调整不能启动运动，请先发送新的运动指令')
            self.sim.command_id += 1
            self.sim.command_ack = self.sim.command_id
            self.sim.command_result = 1
            self.sim.apply_command(command)
            if stop:
                self._neutral()
                self.safety, self.reason = ('WAIT_COMMAND', '已全停，新的运动指令才能重新启动') if self.sim.battery_state() == 0 else ('BATTERY_STOP', '电池异常，已全停')
            else:
                self.owner, self.last_goal, self.safety = source, now, 'RUNNING'
                self.reason = '仿真控制生效（目标有效期3秒，不自动续发）'
            return {'id': self.sim.command_id, 'ack': self.sim.command_ack, 'result': 1,
                    'simulated': True, 'state': 'accepted', 'owner': self.owner}

    def _ordered(self, session, sequence):
        if not isinstance(session, str) or not 1 <= len(session) <= 64 or type(sequence) is not int or not 0 <= sequence <= 0xffffffff:
            raise device_client.DeviceError('控制会话或序号无效')
        previous = self.sequences.get(session)
        if previous is not None and not 0 < ((sequence-previous)&0xffffffff) < 0x80000000:
            raise device_client.DeviceError('旧控制请求已拒绝')
        if previous is None and len(self.sequences) >= 8:
            raise device_client.DeviceError('控制会话已满，请重新进入测试模式')

    def _revoke_vision(self):
        """Only one visual mission owns motion; paused missions retain their slot."""
        for session in self.vision_sessions:
            self.sequences.pop(session,None)
        self.vision_sessions.clear()
        self.control_generation+=1

    def _control_route(self, source, stop=False):
        if self.mode != 'simulation':
            raise device_client.DeviceError('LoRa发送端尚未接入，未向实物发送；管理链不代发运动')
        if source in ('lora', 'vision') and not self.links['lora']:
            raise device_client.DeviceError('LoRa断开，指令未发送')
        if source == 'wifi' and (not self.links['wifi'] or not self.links['spi']):
            raise device_client.DeviceError('2.4G备用通道不可用')
        if self.safety == 'RUNNING' and {'vision':1,'wifi':2,'lora':3}[source] < {'vision':1,'wifi':2,'lora':3}[self.owner]:
            raise device_client.DeviceError('更高优先级控制正在生效，未接管')
        if not stop and source == 'wifi' and self.links['lora']:
            raise device_client.DeviceError('LoRa正常，2.4G不能接管')

    def configure_control(self, action, value, session, sequence, *, client_id=None, manual_epoch=None):
        with self.command_guard:
            with self.guard:
                if action=='recovery_stop':
                    # A browser recovering its manual controls is not an operator STOP.
                    if self.vision_sessions or type(manual_epoch) is not int or manual_epoch!=self.manual_epoch:
                        return {'skipped':True,'manual_epoch':self.manual_epoch}
                    action='stop'
                if action=='heading_target' and manual_epoch is not None and (
                        type(manual_epoch) is not int or manual_epoch!=self.manual_epoch):
                    raise device_client.DeviceError('旧航向请求已因全停失效，请重新操作',code='manual_input_changed')
                hardware_host = self.host if self.mode != 'simulation' and device_client.CLIENT.is_robotfish(self.host) else ''
                hardware_radio = not hardware_host and self.mode != 'simulation' and device_client.CLIENT.lora.status()['connected']
                if hardware_radio:hardware_host=self.host
            if hardware_host or hardware_radio:
                if action=='heading_zero':
                    self._ordered(session,sequence)
                    reference=self.capture_heading_reference()
                    with self.guard:self.sequences[session]=sequence
                    return {'reference':reference,
                            'message':'已将当前 IMU 方向设为 0°；未发送运动命令','simulated':False}
                heading_payload=None
                if action=='heading_target':
                    if not isinstance(value,dict) or set(value)!={'angle_deg','surge_pct'} or any(
                            type(v) not in (int,float) or not math.isfinite(v) for v in value.values()) or not (
                            -180<=value['angle_deg']<=180 and 0<=value['surge_pct']<=100):
                        raise device_client.DeviceError('目标角度需为 -180～180°，推进为 0～100%')
                    view=self.read();reference=view.get('heading_reference') or {}
                    if not reference.get('valid') or not reference.get('imu_valid'):
                        raise device_client.DeviceError('请先建立 0° 零位，并确认新鲜 IMU 遥测')
                    heading_payload={'heading_cw_deg':wrap_degrees(reference['zero_cw_deg']-value['angle_deg']),
                                     'surge_pct':value['surge_pct']}
                if not (action in ('stop','yaw_pid','heading_target') or
                        action=='source' and value in ('wifi','auto','lora') or
                        action=='mode' and type(value) is int and value in (1,2,3) or
                        action=='attitude' and type(value) is bool):
                    raise device_client.DeviceError('无效控制操作或参数')
                if action!='yaw_pid':
                    # Leaving a visual mission must also clear its held native
                    # heading/surge. PID tuning alone keeps the mission running.
                    with self.guard:
                        active=[(key,value) for key,value in self.vision_sessions.items() if isinstance(value,dict)]
                    if action in ('source','mode','attitude'):
                        for key,authorization in active:
                            next_sequence=self.sequences.get(key,0)+1
                            device_client.CLIENT.motion_control(authorization['host'],'stop',authorization['binding'],
                                next_sequence,client_id=key)
                            with self.guard:self.sequences[key]=next_sequence
                    with self.guard:
                        self._revoke_vision()
                        if action=='stop':self.manual_epoch+=1
                if action == 'source':
                    if value not in ('wifi', 'auto','lora'):
                        raise device_client.DeviceError('RobotFish 自动选择 LoRa / Wi-Fi 通道')
                    with self.guard:
                        self.control_source = 'lora' if value=='lora' else 'auto'
                    device_client.CLIENT.set_control_transport(self.control_source)
                    result = {'message': '仅 LoRa 控制，Wi-Fi 只读遥测' if value=='lora' else '已选择 LoRa 主控、Wi-Fi 自动备用', 'simulated': False,
                              'control_transport':self.control_source}
                elif action == 'mode' and type(value) is int and value in (1, 2, 3):
                    result = device_client.CLIENT.motion_control(hardware_host, 'mode', session, sequence, client_id=client_id, mode=value)
                    result['message'] = '运动模式已应用，没有启动或续期运动'
                elif action == 'stop':
                    result = device_client.CLIENT.motion_control(hardware_host, 'stop', session, sequence, client_id=client_id)
                    result['message'] = '已全停，等待新的有效运动目标'
                    result['manual_epoch']=self.manual_epoch
                elif action=='heading_target':
                    result=device_client.CLIENT.motion_control(hardware_host,'heading_target',session,sequence,
                                                               client_id=client_id,**heading_payload)
                    if result.get('accepted') or result.get('queued'):
                        with self.guard:
                            self.heading_goal={**heading_payload,'relative_deg_at_send':value['angle_deg'],
                                'requested_at':time.time(),'reference_id':reference['calibration_id']}
                    result['message']='指定航向已提交；后续闭环由 S3 本地 IMU 执行，视觉仅观测'
                elif action == 'attitude' and type(value) is bool:
                    result = device_client.CLIENT.motion_control(hardware_host, 'attitude_on' if value else 'attitude_off',
                        session, sequence, client_id=client_id)
                    result['message'] = 'yaw 角度闭环设置已提交，以鱼端状态为准；设置本身不启动运动'
                elif action == 'yaw_pid':
                    result = device_client.CLIENT.motion_control(hardware_host, 'yaw_pid', session, sequence,
                        client_id=client_id, pid=value)
                    result['message'] = 'PID 参数已提交，以鱼端回读值为准；开关状态不变'
                    if result.get('queued') or result.get('accepted'):
                        event('yaw_pid_requested',host=hardware_host,pid=value,transport=result.get('transport'),
                              queued=result.get('queued',False),accepted=result.get('accepted',False))
                else:
                    raise device_client.DeviceError('无效控制操作或参数')
                return result
            with self.guard:
                self._ordered(session, sequence)
                if action == 'source':
                    if value not in ('lora','wifi','vision'):
                        raise device_client.DeviceError('无效控制来源')
                    self.control_source = value
                    message = '已选择控制通道；控制权仍由有效指令与优先级决定'
                elif action == 'mode':
                    if type(value) is not int or value not in (1,2,3):
                        raise device_client.DeviceError('无效运动模式')
                    self._advance(time.monotonic())
                    self._control_route(self.control_source)
                    self.sim.mode = value
                    self._render_axes(time.monotonic())
                    message = '模式已独立应用（仿真），没有启动或续期运动'
                else:
                    raise device_client.DeviceError('无效配置操作')
                self.sequences[session] = sequence
                return {'mode':self.sim.mode if self.mode=='simulation' else None,
                        'source':self.control_source,'owner':self.owner if self.mode=='simulation' else 'unknown',
                        'sequence':sequence,'message':message,'simulated':self.mode=='simulation'}

    def _render_axes(self, now):
        if self.axes is None or self.safety != 'RUNNING':
            return
        frame = allocate(self.sim.mode,self.axes,now*1000)
        for key,value in frame.items():
            setattr(self.sim,key,value)
        self.sim.pitch = 90-self.axes['heave']*.9
        self.sim.power = abs(self.axes['surge'])
        self.sim.action = 1 if self.axes['surge']>0 else 2 if self.axes['surge']<0 else 3 if self.axes['yaw']<0 else 4 if self.axes['yaw']>0 else 0

    def heading_reference_state(self,view):
        feedback=view.get('attitude_control') or {};uptime=view.get('diagnostics',{}).get('uptime_ms')
        with self.guard:
            if type(uptime) is int:
                if self.heading_uptime is not None and ((uptime-self.heading_uptime)&0xffffffff)>=0x80000000:
                    self.heading_reference=self.heading_goal=None
                self.heading_uptime=uptime
            if self.heading_reference and self.heading_reference['host']!=self.host:
                self.heading_reference=self.heading_goal=None
            reference=dict(self.heading_reference or {});goal=dict(self.heading_goal or {})
        imu_valid=(view.get('online') is True and feedback.get('heading_valid') is True and
                   feedback.get('body_valid') is True and type(feedback.get('body_yaw_deg')) in (int,float)
                   and math.isfinite(feedback['body_yaw_deg']))
        result={**reference,'valid':bool(reference),'imu_valid':imu_valid,
                'current_deg':None,'target_deg':None,'target_confirmed':False,'goal':goal}
        if reference and imu_valid:
            result['current_deg']=wrap_degrees(reference['zero_cw_deg']-feedback['body_yaw_deg'])
            target=feedback.get('requested_heading_cw_deg') if feedback.get('heading_target_active') else feedback.get('heading_target_deg')
            if type(target) in (int,float) and math.isfinite(target):
                result['target_deg']=wrap_degrees(reference['zero_cw_deg']-target)
                result['target_confirmed']=bool(goal and feedback.get('heading_target_active') and
                    abs(wrap_degrees(target-goal['heading_cw_deg']))<.021)
        return result

    def capture_heading_reference(self,calibration=None):
        """Store an explicitly requested calibration. Never send an actuator command."""
        view=self.read();feedback=view.get('attitude_control') or {}
        if not (view.get('online') and feedback.get('heading_valid') and feedback.get('body_valid')):
            raise device_client.DeviceError('建立零位需要新鲜、有效的鱼体 IMU')
        value=feedback.get('body_yaw_deg');stamp=view.get('checked_at',time.time())
        source_id=view.get('diagnostics',{}).get('uptime_ms')
        if calibration is not None:
            value=calibration.get('imu_zero_cw_deg');stamp=calibration.get('image_sample_time')
            old_id=calibration.get('source_id')
            if type(old_id) is int and type(source_id) is int and ((source_id-old_id)&0xffffffff)>=0x80000000:
                raise device_client.DeviceError('设备已重启，请重新标定鱼头')
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in (value,stamp)) or not -180<=value<=180:
            raise device_client.DeviceError('零位标定数据无效')
        with self.guard:
            self.heading_reference={'host':self.host,'zero_cw_deg':value,'captured_at':stamp,
                'source_id':source_id,'calibration_id':(calibration or {}).get('calibration_id') or 'imu-'+str(time.time_ns()),
                'visual_zero_world_deg':(calibration or {}).get('visual_zero_world_deg'),
                'source':'VISUAL_HEAD_CALIBRATION' if calibration else 'MANUAL_IMU_ZERO'}
        return self.heading_reference_state(view)

    def page_state(self,live_process=None):
        with self.guard:
            if live_process is not None and self.mode!='simulation' and self.host:
                snapshot=self.vision_snapshot
                if snapshot and snapshot[0] is live_process and 0<=time.time()-snapshot[1]['checked_at']<=.35:
                    view=snapshot[1]
                else:
                    view=empty_state('robotfish_http','等待后台更新遥测')
                return dict(view,mode=self.mode,manual_epoch=self.manual_epoch,vision_active=bool(self.vision_sessions))
        view=self.read()
        with self.guard:return dict(view,mode=self.mode,manual_epoch=self.manual_epoch,vision_active=bool(self.vision_sessions))

    def vision_telemetry(self,live_process=None):
        with self.guard:generation=self.generation
        view=self.read()
        if live_process is not None:
            with self.guard:
                if generation==self.generation and self.host==view.get('host'):
                    self.vision_snapshot=(live_process,view)
        feedback=view.get('attitude_control',{})
        yaw,age=feedback.get('device_yaw_cw_deg',feedback.get('body_yaw_deg')),feedback.get('age_ms')
        device_valid=(view.get('online') is True and feedback.get('device_heading_valid',
                      feedback.get('heading_valid') is True and feedback.get('body_valid') is True)
                      and all(type(v) in (int,float) and math.isfinite(v) for v in (yaw,age)) and age>=0)
        valid=device_valid and age<=350
        source_id=view.get('diagnostics',{}).get('uptime_ms')
        allocation=(view.get('diagnostics') or {}).get('allocation') or {}
        angle_age=view.get('imu',{}).get('age_ms')
        # body_yaw uses the filtered ANGLE sample. feedback.age_ms is the older
        # of angle/rate packets and remains the validity gate, not its timestamp.
        sample_age=angle_age if type(angle_age) in (int,float) and math.isfinite(angle_age) and angle_age>=0 else age
        return {'valid':bool(valid),'reason':'' if valid else 'imu_stale' if device_valid else 'imu_unavailable',
                'yaw_cw_deg':yaw if valid else None,
                'feedback_time':view.get('checked_at',time.time())-age/1000 if valid else None,
                'sample_time':view.get('checked_at',time.time())-sample_age/1000 if valid else None,
                'telemetry_time':view.get('checked_at'),
                'source_id':source_id,
                'heading_reference':view.get('heading_reference') or {},
                'actuators':dict(view.get('actuators') or {}),
                'allocation':{key:allocation.get(key) for key in
                    ('written_common_pct','written_differential_pct','tail_drive_pct','tail_bias_pct','tail_frequency_hz','tail_amplitude_deg',
                     'written_tail_front_offset_deg','written_tail_rear_offset_deg','effective_tail_bias_deg','effective_tail_amplitude_deg')},
                'control':{**(view.get('control') or {}),'lora_sequence':view.get('diagnostics',{}).get('lora',{}).get('last_sequence')},
                'onboard':{'yaw_active':feedback.get('yaw_active') is True,
                    'heading_target_active':feedback.get('heading_target_active') is True,
                    'heading_target_cw_deg':feedback.get('heading_target_deg'),
                    'error_cw_deg':feedback.get('yaw_error_deg'),'output_right_pct':feedback.get('yaw_correction_pct'),
                    'p':feedback.get('yaw_p'),'i':feedback.get('yaw_i'),'d':feedback.get('yaw_d'),
                    'period_ms':feedback.get('pid_period_ms')},
                'source':'MAPPED_BODY_IMU','simulated':view.get('simulated',False)}

    def prepare_vision(self,session,sequence):
        with self.command_guard:
            with self.guard:
                self._ordered(session,sequence)
                hardware=self.mode!='simulation' and device_client.CLIENT.is_robotfish(self.host)
                host=self.host
                generation=self.control_generation
            if hardware:
                binding=device_client.CLIENT.control_binding(host,session)
                view=device_client.CLIENT.robot(host)
                if view.get('attitude_control',{}).get('heading_target_supported') is not True:
                    raise device_client.DeviceError('循迹需要支持航向目标的 S3 固件，请烧录 2.7.0 或更新固件',code='unsupported_control')
                if view.get('attitude_control',{}).get('heading_tail_guidance_supported') is not True:
                    raise device_client.DeviceError('实测动力循迹需要 2.7.3-tail-guidance 固件，请先升级并重新连接',code='unsupported_control')
                if view.get('attitude_control',{}).get('heading_allocation_profile')!='hybrid_gait_tail_bias':
                    raise device_client.DeviceError('摆尾＋双桨循迹需要 2.7.5-hybrid-guidance 固件，请先升级并重新连接',code='unsupported_control')
                if (view.get('attitude_control',{}).get('heading_tail_amplitude_gain') or 0)<1.5:
                    raise device_client.DeviceError('加大摆幅的循迹需要 2.7.6-strong-tail 固件，请先升级并重新连接',code='unsupported_control')
                if view.get('attitude_control',{}).get('heading_bias_priority_supported') is not True:
                    raise device_client.DeviceError('转向优先的摆尾循迹需要 2.7.7-steering-priority 固件，请先升级并重新连接',code='unsupported_control')
                if view.get('control',{}).get('lora_healthy') is True:
                    raise device_client.DeviceError('LoRa 仍占有主控，请等待鱼端释放后再启动 Wi-Fi 循迹')
                with self.guard:
                    self._revoke_vision()
                    generation=self.control_generation
                    self.manual_epoch+=1
                device_client.CLIENT.motion_control(host,'stop',binding,sequence,client_id=session+'-setup',via_wifi=True)
                if view.get('motion',{}).get('mode')!=3:
                    device_client.CLIENT.motion_control(host,'mode',binding,sequence,client_id=session,mode=3,via_wifi=True)
                    view=device_client.CLIENT.robot(host)
                ready=view.get('motion',{}).get('mode')==3
                with self.guard:
                    if generation!=self.control_generation:raise device_client.DeviceError('视觉启动期间控制权已变化')
                    if ready:
                        self.sequences[session]=sequence
                        self.vision_sessions[session]={'generation':generation,'binding':binding,'host':host,'transport':'wifi'}
                return {'ready':ready,'mode':3 if ready else view.get('motion',{}).get('mode'),'yaw_owner':'S3',
                        'simulated':False,'message':'S3 角度环与 PC 视觉/速度环已准备' if ready else '等待鱼端确认混合模式，请稍后再次启动'}
            with self.guard:
                return {'ready':False,'mode':None,'simulated':True,'yaw_owner':None,
                        'message':'旧内置模型不包含 S3 角度环，请使用完整透视循迹仿真脚本'}

    def vision_command(self,action,payload,session,sequence,*,release=False):
        if action not in ('heading_target','stop'):raise device_client.DeviceError('视觉只发送航向目标或全停')
        with self.command_guard:
            with self.guard:
                self._ordered(session,sequence)
                authorization=self.vision_sessions.get(session)
                if not isinstance(authorization,dict) or authorization['generation']!=self.control_generation:
                    raise device_client.DeviceError('视觉任务已退出或被人工接管，需要重新启动循迹',code='vision_session_changed')
                host,binding=authorization['host'],authorization['binding']
                if host!=self.host:raise device_client.DeviceError('视觉设备已变化',code='vision_session_changed')
                if release and action=='stop':self._revoke_vision()
            try:
                if device_client.CLIENT.control_binding(host,session)!=binding:
                    raise device_client.DeviceError('控制会话已变化，请重新启动视觉循迹',code='control_session_changed')
                result=device_client.CLIENT.motion_control(host,action,binding,sequence,client_id=session,via_wifi=True,**payload)
            except device_client.DeviceError as exc:
                if not release and exc.code in ('control_session_changed','lora_primary_active'):
                    with self.guard:self._revoke_vision()
                raise
            if not release:
                with self.guard:self.sequences[session]=sequence
            return result

    def target(self, axes, session, sequence, source=None, *, client_id=None, manual_epoch=None):
        if not isinstance(axes,dict) or set(axes) != {'surge','yaw','heave'} or any(type(value) not in (float,int) or not -100 <= value <= 100 for value in axes.values()):
            raise device_client.DeviceError('三轴目标须为-100～100的有限数值')
        with self.command_guard:
            with self.guard:
                if manual_epoch is not None and (type(manual_epoch) is not int or manual_epoch!=self.manual_epoch):
                    raise device_client.DeviceError('旧按键已因全停失效，请松开后重新操作',code='manual_input_changed')
                hardware_host = self.host if self.mode != 'simulation' and device_client.CLIENT.is_robotfish(self.host) else ''
                hardware_radio = not hardware_host and self.mode != 'simulation' and device_client.CLIENT.lora.status()['connected']
                if hardware_radio:hardware_host=self.host
            if hardware_host or hardware_radio:
                if source=='vision' and hardware_host:
                    raise device_client.DeviceError('旧版 PC 转向输出已停用，请重启视觉以使用 S3 航向目标')
                if source not in (None, 'auto', 'wifi', 'lora'):
                    raise device_client.DeviceError('RobotFish 自动选择 LoRa / Wi-Fi 通道')
                with self.guard:
                    self._revoke_vision()
                result = device_client.CLIENT.motion_control(hardware_host, 'target', session, sequence, client_id=client_id, axes=dict(axes))
                return result
            with self.guard:
                self._ordered(session,sequence)
                now=time.monotonic()
                self._advance(now)
                source=source or self.control_source
                if source not in ('lora','wifi','vision'):
                    raise device_client.DeviceError('无效控制来源')
                if source=='vision' and self.vision_sessions.get(session)!=self.control_generation:
                    raise device_client.DeviceError('视觉任务已退出或被人工接管，需要重新启动循迹')
                stopped=not any(axes.values())
                self._control_route(source,stopped)
                if not stopped:
                    if self.sim.battery_state()!=0:
                        raise device_client.DeviceError('电池异常，禁止运动')
                    if self.safety!='RUNNING' and (not self.links['spi'] or self.links['upgrading']):
                        raise device_client.DeviceError('SPI断链或升级中，禁止启动')
                    if source!='vision' and self.owner!=source:
                        self._revoke_vision()
                    self.axes=dict(axes)
                    self.owner,self.last_goal,self.safety=source,now,'RUNNING'
                    self.sim.failsafe=False
                    self.reason='三轴目标生效（仿真）'
                    self._render_axes(now)
                else:
                    self._neutral()
                    self.safety='BATTERY_STOP' if self.sim.battery_state()!=0 else 'WAIT_COMMAND'
                    self.reason='已全停，等待新的有效目标'
                self.sequences[session]=sequence
                self.sim.command_id+=1
                self.sim.command_ack=self.sim.command_id
                self.sim.command_result=1
                return {'id':self.sim.command_id,'sequence':sequence,'axes':dict(axes),
                        'mode':self.sim.mode,'owner':self.owner,'simulated':True}

    def read(self):
        with self.guard:
            mode, host = self.mode, self.host
            if mode == 'simulation':
                self._advance(time.monotonic())
                self._render_axes(time.monotonic())
                raw = self.sim.robot()
                view = device_client.normalize_robot(raw, 'local-simulation')
                view.update(simulated=True, telemetry_source='simulation', safety_mode=self.safety,
                            owner=self.owner, reason=self.reason, links=dict(self.links),
                            camera_stream_url='', camera_capture_url='', camera=True)
                view['control']={'mode':self.sim.mode,'source':self.control_source,'axes':self.axes or {'surge':0,'yaw':0,'heave':0}}
                return view
        if mode in ('bench', 'mission') and host:
            view = device_client.CLIENT.robot(host)
            if view.get('firmware') == 'robotfish':
                view['simulated'] = False
                view['heading_reference']=self.heading_reference_state(view)
                return view
            view.update(simulated=False, telemetry_source='http_spi' if mode == 'bench' else 'wifi_spi',
                        owner='unknown', safety_mode='UNKNOWN',
                        reason='S3 Wi-Fi遥测；运动指令仍使用LoRa，未从管理链发送')
            view['control']={'mode':view.get('motion',{}).get('mode'),'source':self.control_source,'axes':None}
            return view
        view=empty_state('wifi_spi', '请登录并选择S3设备，以接收Wi-Fi遥测；LoRa发送端尚未接入')
        view['control']={'mode':None,'source':self.control_source,'axes':None}
        return view

    def _append(self, view):
        act, battery = view.get('actuators', {}), view.get('battery', {})
        valid = bool(view.get('online'))
        latency_ms = view.get('telemetry_rtt_ms')
        if latency_ms is None and view.get('link', {}).get('round_trip_us') is not None:
            latency_ms = view['link']['round_trip_us'] / 1000
        row = {'time': datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
               'source': view['telemetry_source'], 'valid': valid,
               'battery_v': battery.get('voltage') if valid and battery.get('valid') else None,
               'power_pct': view.get('motion', {}).get('power') if valid else None,
               'latency_ms': latency_ms if valid else None,
               'owner': view.get('owner', 'unknown'), 'safety': view.get('safety_mode', 'UNKNOWN'),
               'reason': view.get('reason', ''),
               'imu_valid': bool(valid and view.get('imu', {}).get('valid')),
               'imu_age_ms': view.get('imu', {}).get('age_ms') if valid else None,
               'control_route': view.get('control', {}).get('route', '')}
        for axis in ('roll', 'pitch', 'yaw'):
            row[axis + '_deg'] = view.get('imu', {}).get(axis) if row['imu_valid'] else None
        for key, suffix in (('tail1', '_deg'), ('tail2', '_deg'), ('left_fin', '_deg'),
                            ('right_fin', '_deg'), ('left_esc', '_pct'), ('right_esc', '_pct')):
            row[key + suffix] = act.get(key) if valid else None
        if len(self.rows) == MAX_RECORDS:
            self.dropped += 1
        self.rows.append(row)

    def capture(self, action):
        with self.guard:
            if action == 'start':
                if self.mode == 'mission' and not self.host:
                    raise device_client.DeviceError('请先登录并选择S3遥测设备')
                source = {'simulation': 'simulation', 'mission': 'wifi_spi', 'bench': 'http_spi'}[self.mode]
                if self.mode != 'simulation' and device_client.CLIENT.is_robotfish(self.host):
                    source = 'robotfish_http'
                if any(row['source'] != source for row in self.rows):
                    raise device_client.DeviceError('记录来源已变化；请先导出并清空旧记录，避免混合仿真和实物数据')
                self.recording, self.last_sample = True, 0.0
                self.generation += 1
            elif action == 'stop':
                self.recording = False
                self.generation += 1
            elif action == 'clear':
                if self.recording:
                    raise device_client.DeviceError('请先停止记录，再清空数据')
                self.rows.clear()
                self.raw_rows.clear()
                self.raw_dropped = self.raw_lost = 0
                self.dropped, self.capture_error = 0, ''
            else:
                raise device_client.DeviceError('无效记录操作')
        return self.data()

    def data(self):
        with self.guard:
            return {'recording': self.recording, 'count': len(self.rows), 'dropped': self.dropped,
                    'capacity': MAX_RECORDS, 'sample_interval_ms': 1000, 'error': self.capture_error,
                    'mode': self.mode, 'rows': list(self.rows)[-600:]}

    def export(self, format):
        with self.guard:
            rows = list(self.rows)
            dropped = self.dropped
        if format == 'json':
            return json.dumps({'schema': 1, 'time_zone': 'UTC', 'dropped': dropped,
                               'units': {'battery_v': 'V', '*_deg': 'deg', '*_pct': '%', 'latency_ms': 'ms'},
                               'samples': rows}, ensure_ascii=False, indent=2).encode(), 'application/json'
        if format != 'csv':
            raise device_client.DeviceError('仅支持CSV或JSON导出')
        output = io.StringIO(newline='')
        writer = csv.DictWriter(output, fieldnames=FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: "'" + v if isinstance(v, str) and v.startswith(('=', '+', '-', '@')) else v for k, v in row.items()})
        return output.getvalue().encode('utf-8-sig'), 'text/csv; charset=utf-8'


STATION = Workstation()
