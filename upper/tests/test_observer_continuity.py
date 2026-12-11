"""Observer-to-sender continuity using synthetic frames; no device or camera."""
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'vision/src'))
from observer_runtime import ObserverSession
from pool_perspective import PoolPerspective,transform_points
from web_runtime import WebBridge,WorkstationComm


class ObserverContinuityTests(unittest.TestCase):
    def test_single_fish_relock_and_path_warnings(self):
        clock=[1000.]
        with tempfile.TemporaryDirectory() as folder,patch.dict(os.environ,{
                'ROBOFISH_PARENT_TOKEN':'fixture','ROBOFISH_VISION_TOKEN':'fixture'}), \
                patch('observer_runtime.time.time',side_effect=lambda:clock[0]), \
                patch('web_runtime.time.monotonic',side_effect=lambda:clock[0]):
            bridge=WebBridge(observer=True)
            bridge.parent=Mock(return_value={'accepted':True,'ready':True,'mode':3,'yaw_owner':'S3'})
            det=SimpleNamespace(position=(100,100),confidence=.9,metrics={'track_id':1})
            session=ObserverSession('0','fixture.pt',bridge,detector=SimpleNamespace(update=lambda *_:det),
                                    output=folder,calibration=Path(folder)/'pool.json')
            frame=np.full((401,801,3),180,np.uint8)
            session.field=PoolPerspective(4.,2.).calibrate([[0,0],[800,0],[800,400],[0,400]],frame.shape)
            def receive(dt):
                clock[0]+=dt
                bridge.yaw_sample={'valid':True,'yaw_cw_deg':0.,'sample_time':clock[0],'source_id':1000}
                session.accept_frame(session.index+1,clock[0],frame)
            def action(task,**args):
                bridge.events.put(dict(id=1,task=task,**args))
                session.actions()
            receive(0.)
            session.comm=WorkstationComm(bridge,start_sender=False)
            session.head={'imu_zero_cw_deg':0.,'visual_zero_world_deg':0.,'source_id':1000,'imu_aligned':True}
            action('down',x=.125,y=.25);action('move',x=.5,y=.25);action('up',x=.5,y=.35)
            self.assertIn('弯道太小',session.status)
            with patch('observer_runtime.cv2.circle',wraps=cv2.circle) as circles:
                session.raw_overlay()
            index,_=session.guide.tight_bends[0]
            marker=transform_points(np.linalg.inv(session.field.matrix),[session.guide.path[index]])[0]
            self.assertIn((tuple(np.rint(marker).astype(int)),12,(0,0,255),2),
                          [call.args[1:] for call in circles.call_args_list])
            action('AUTO_START')
            self.assertIn('弯道太小',session.status)
            self.assertTrue(session.automatic)
            last=session.planar_kf.last_meas_time
            det.position=None;det.metrics['track_id']=None
            for _ in range(14):receive(.04)
            det.position=(113,100);det.metrics['track_id']=2
            receive(.05)  # 0.61 s since the last visual fix; displacement 0.065 m.
            self.assertEqual(session.motion_id,(session.pool_id,2))
            self.assertEqual(session.planar_kf.last_meas_time,last)
            self.assertEqual(session.planar_kf.reacquire_count,1)
            receive(.04)
            self.assertTrue(session.automatic and session.comm.authorized)
            self.assertTrue(session.estimator['measurement_accepted'])
            det.position=(700,100);det.metrics['track_id']=3
            receive(.04)
            self.assertFalse(session.automatic)
            self.assertEqual(session.comm.last_stop_reason,'track_changed')
            action('down',x=.125,y=.25)
            self.assertFalse(session.guide.tight_bends)
            action('move',x=.5,y=.25);action('up',x=.8,y=.3)
            self.assertNotIn('弯道太小',session.status)
            self.assertFalse(session.guide.tight_bends)

    def test_expired_prediction_uses_original_pause_deadline_and_never_restarts_control(self):
        clock=[1000.]
        with tempfile.TemporaryDirectory() as folder,patch.dict(
                os.environ,{'ROBOFISH_PARENT_TOKEN':'fixture','ROBOFISH_VISION_TOKEN':'fixture'}), \
                patch('observer_runtime.time.time',side_effect=lambda:clock[0]), \
                patch('web_runtime.time.monotonic',side_effect=lambda:clock[0]):
            bridge=WebBridge(observer=True)
            bridge.parent=Mock(return_value={'accepted':True,'ready':True,'mode':3,'yaw_owner':'S3'})
            detection=SimpleNamespace(position=(300,250),confidence=.9,
                metrics={'body_bbox':(250,225,350,275),'track_id':1,'tracking_mode':'YOLO_DETECTION'})
            detector=SimpleNamespace(device='cpu',last_speed={},update=lambda *_:detection)
            session=ObserverSession('0','fixture.pt',bridge,detector=detector,
                output=folder,calibration=Path(folder)/'pool.json')
            image=np.full((500,1000,3),180,np.uint8)
            session.field=PoolPerspective(3.,1.6).calibrate([[0,0],[999,0],[999,499],[0,499]],image.shape)
            session.head={'imu_zero_cw_deg':0.,'visual_zero_world_deg':0.,'source_id':1000,'imu_aligned':True}
            for i in range(20):
                clock[0]=1000.+i*.04;detection.position=(300+i,250)
                session.accept_frame(i,clock[0],image)
            point=session.position()
            session.guide.start([point,point+[.6,0.]],point,session.track_time,[1.,0.])
            session.comm=WorkstationComm(bridge,start_sender=False)
            self.assertTrue(session.comm.ensure_bionic_mode())
            session.automatic=session.tracking=bridge.control_enabled=True
            last_visual=session.planar_kf.last_meas_time
            detection.position=None;detection.metrics.update(track_id=None,body_bbox=None)
            paused_at=None
            for i in range(20):
                clock[0]+=.04
                bridge.yaw_sample={'valid':True,'yaw_cw_deg':0.,'sample_time':clock[0]-.02,'source_id':2000+i}
                session.accept_frame(20+i,clock[0],image)
                if session.comm.command_status['paused'] and paused_at is None:
                    paused_at=clock[0]
                    self.assertGreater(session.track_time-last_visual,.4)
                session.comm.send_latest()
            self.assertIsNotNone(paused_at)
            self.assertFalse(session.automatic or session.tracking or session.comm.authorized)
            self.assertEqual(session.comm.last_stop_reason,'waiting_feedback')
            self.assertEqual(bridge.parent.call_args.args[0]['task'],'stop')
            calls=bridge.parent.call_count
            # Recovered position may revive estimation, not a revoked motion session.
            detection.metrics.update(track_id=1,tracking_mode='YOLO_DETECTION')
            for i in range(2):
                detection.position=(340+i,250);clock[0]+=.04
                session.accept_frame(40+i,clock[0],image)
            self.assertEqual(session.estimator['source'],'MEASUREMENT')
            self.assertFalse(session.automatic or session.comm.authorized)
            self.assertEqual(bridge.parent.call_count,calls)

    def test_missing_detection_keeps_kf_and_aligned_imu_then_confirms_recovery(self):
        clock=[1000.]
        with tempfile.TemporaryDirectory() as folder,patch.dict(
                os.environ,{'ROBOFISH_PARENT_TOKEN':'fixture','ROBOFISH_VISION_TOKEN':'fixture'}), \
                patch('observer_runtime.time.time',side_effect=lambda:clock[0]):
            bridge=WebBridge(observer=True)
            bridge.parent=Mock(side_effect=AssertionError('no hardware calls'))
            detection=SimpleNamespace(position=(300,250),confidence=.9,
                metrics={'body_bbox':(250,225,350,275),'track_id':1,'tracking_mode':'YOLO_DETECTION'})
            detector=SimpleNamespace(device='cpu',last_speed={},update=lambda *_:detection)
            session=ObserverSession('0','fixture.pt',bridge,detector=detector,
                output=folder,calibration=Path(folder)/'pool.json')
            image=np.full((500,1000,3),180,np.uint8)
            session.field=PoolPerspective(3.,1.6).calibrate([[0,0],[999,0],[999,499],[0,499]],image.shape)
            yaw=[0.]
            bridge.get_yaw_sample_at=Mock(side_effect=lambda stamp:{
                'valid':True,'yaw_cw_deg':yaw[0],'sample_time':stamp,'source_id':int(clock[0]*1000)})
            for i in range(20):
                clock[0]=1000.+i*.04;detection.position=(300+i,250)
                session.accept_frame(i,clock[0],image)
            last=session.planar_kf.last_meas_time;identity=session.motion_id
            detection.position=None;detection.metrics.update(track_id=None,body_bbox=None)
            clock[0]+=.04;yaw[0]=2.
            session.accept_frame(20,clock[0],image)
            self.assertEqual(session.motion_id,identity)
            self.assertEqual(session.planar_kf.last_meas_time,last)
            self.assertEqual(session.estimator['source'],'PREDICTION')
            self.assertTrue(session.estimator['valid'] and session.estimator['imu_used'])
            bridge.get_yaw_sample_at.assert_called_with(session.track_time)
            # Optical flow cannot masquerade as a new detector-confirmed position.
            detection.position=(320,250);detection.metrics.update(track_id=1,tracking_mode='MEASURED_FLOW')
            clock[0]+=.04;session.accept_frame(21,clock[0],image)
            self.assertEqual(session.planar_kf.last_meas_time,last)
            detection.metrics['tracking_mode']='YOLO_DETECTION'
            for i in range(2):
                point=session.planar_kf.x[:2]+.04*session.planar_kf.x[2:]
                detection.position=transform_points(np.linalg.inv(session.field.matrix),[point])[0]
                clock[0]+=.04;session.accept_frame(22+i,clock[0],image)
                self.assertEqual(session.estimator['measurement_accepted'],i==1)
            self.assertAlmostEqual(session.planar_kf.last_meas_time,session.track_time)
            self.assertEqual(session.estimator['source'],'MEASUREMENT')
            bridge.parent.assert_not_called()

    def test_brief_gap_preserves_path_and_epoch_change_stops(self):
        clock=[1000.]
        with patch.dict(os.environ,{'ROBOFISH_PARENT_TOKEN':'fixture','ROBOFISH_VISION_TOKEN':'fixture'}), \
             patch('observer_runtime.WhiteHeadPoint.measure',side_effect=AssertionError('white head must not run')), \
             patch('observer_runtime.time.time',side_effect=lambda:clock[0]), \
             patch('web_runtime.time.monotonic',side_effect=lambda:clock[0]):
            bridge=WebBridge(observer=True)
            bridge.parent=Mock(return_value={'accepted':True,'ready':True,'mode':3,'yaw_owner':'S3'})
            tracker=SimpleNamespace(device='cpu',last_speed={},update=lambda *_:SimpleNamespace(
                position=(500,250),confidence=.99,metrics={'body_bbox':(400,150,600,350),'track_id':1}))
            folder=ROOT/'build/checks/host-continuity-check'
            session=ObserverSession('0','fixture.pt',bridge,detector=tracker,output=folder,calibration=folder/'unused.json')
            self.assertEqual(session.speed_source,'body_center')
            frame=np.full((500,1000,3),200,np.uint8)
            cv2.ellipse(frame,(500,250),(80,23),0,0,360,(20,20,20),-1)
            for index in range(6):
                clock[0]=1000.+index*.04
                session.accept_frame(index,clock[0],frame)
                if index==0:session.field=PoolPerspective(3.,1.6).calibrate([[0,0],[999,0],[999,499],[0,499]],frame.shape)
            session.head={'imu_zero_cw_deg':0.,'visual_zero_world_deg':0.,'source_id':1000,'imu_aligned':True}
            session.comm=WorkstationComm(bridge,start_sender=False)
            session.path_px=[(500,250),(900,250)]
            bridge.yaw_sample={'valid':True,'yaw_cw_deg':0.,'sample_time':clock[0]-.02,'source_id':1000}
            bridge.events.put({'id':1,'task':'AUTO_START'});session.actions()
            self.assertTrue(session.automatic and session.comm.authorized)

            def receive(valid,uptime):
                clock[0]+=.04
                bridge.yaw_sample={'valid':valid,'yaw_cw_deg':0.,'sample_time':clock[0]-.02,'source_id':uptime}
                session.accept_frame(session.index+1,clock[0],frame)
                session.comm.send_latest()

            receive(True,1100)
            self.assertEqual(bridge.parent.call_args.args[0]['task'],'heading')
            self.assertGreater(bridge.parent.call_args.args[0]['surge_pct'],0.)
            self.assertIsNone(session.nose_px)
            self.assertGreater(session.comm.speed_status['observation_age_ms'],290)
            self.assertLess(session.comm.speed_status['receipt_age_ms'],1)
            progress=session.guide.progress_m
            stamp=session.guidance['position_sample_time']
            with patch.object(session,'position',return_value=session.position()+[.32,.12]):
                receive(True,1120)
            self.assertFalse(session.guidance['position_accepted'])
            self.assertEqual(session.guidance['position_sample_time'],stamp)
            if session.planar_kf is not None:
                self.assertEqual(session.planar_kf.last_meas_time,stamp)
                self.assertLess(abs(session.guide.progress_m-progress),.02)
            else:
                self.assertEqual(session.velocity._history[-1][0],stamp)
                self.assertEqual(session.comm.speed_status['receipt_age_ms'],40)
                self.assertEqual(session.guide.progress_m,progress)
            receive(False,1140)
            self.assertTrue(session.automatic and session.tracking and session.comm.authorized)
            self.assertTrue(session.comm.command_status['paused'])
            self.assertEqual(bridge.parent.call_args.args[0]['task'],'stop')
            receive(True,1180)
            self.assertTrue(session.automatic and session.comm.authorized)
            self.assertFalse(session.comm.command_status['paused'])
            self.assertGreaterEqual(session.guide.progress_m,progress)
            self.assertEqual(bridge.parent.call_args.args[0]['task'],'heading')
            self.assertEqual(session.comm.pause_count,1)
            receive(True,5)
            self.assertFalse(session.automatic or session.tracking or session.comm.authorized)
            self.assertEqual(session.comm.last_stop_reason,'imu_epoch_changed')


if __name__=='__main__':unittest.main()
