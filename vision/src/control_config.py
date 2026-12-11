"""PC visual/speed settings. Angle PID gains belong to the S3 configuration."""
import json
import math
from pathlib import Path


def load_control_config():
    data = json.loads((Path(__file__).resolve().parents[1]/'configs/control.json').read_text(encoding='utf-8'))
    if data.get('speed_feedback_source','body_center') not in ('white_head_forward','body_center'):
        raise ValueError('Unknown speed feedback source')
    guidance = data['guidance']
    if type(guidance['adaptive_rounding']) is not bool:
        raise ValueError('guidance.adaptive_rounding must be boolean')
    for group in ('model','speed','guidance'):
        for key,value in data[group].items():
            if group=='guidance' and key=='adaptive_rounding':
                continue
            if group=='speed' and key=='profile_file':
                if value is not None and (not isinstance(value,str) or not value.strip()):
                    raise ValueError('Speed profile_file must be a path or null')
                continue
            if type(value) not in (int,float) or not math.isfinite(value) or value<0:
                raise ValueError(f'Invalid control setting: {group}.{key}')
    if (not 0<data['feedback_max_age_s']<=1 or not 0<=data.get('camera_latency_s',.3)<=2 or data['speed']['reference_mps']<=0
            or not 0<data['speed'].get('overspeed_cut_band_mps',.04)<=1
            or not 0<=data['speed']['turn_min_power_pct']<=100
            or not 0<data['model']['confidence']<1 or data['model']['imgsz']<32
            or not 0<guidance['min_lookahead_m']<=guidance['lookahead_m']
            or not 0<guidance['heading_reference_rate_deg_s']<=180
            or not 0<=guidance['max_curve_heading_deg']<=45
            or not 0<=guidance.get('cross_track_integral_gain',0.)<=5
            or not 0<=guidance.get('max_cross_track_integral_deg',16.)<=30
            or not 0<guidance['min_speed_mps']<=guidance['cruise_speed_mps']
            or any(guidance[key]<=0 for key in ('min_turn_radius_m','reverse_decel_mps2',
                       'heading_lookahead_s','turn_budget_rps','fix_speed_mps'))):
        raise ValueError('Invalid model or control ranges')
    curve=data.get('curve_speed',{})
    validation=data.get('trace_validation',{})
    if type(curve.get('enabled',False)) is not bool or type(validation.get('enabled',False)) is not bool:
        raise ValueError('Feature enabled flags must be boolean')
    if curve:
        for key in ('gentle_speed_mps','tight_speed_mps','simplify_tolerance_m','max_rounding_offset_m'):
            value=curve.get(key)
            if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
                raise ValueError('Invalid curve-speed setting: '+key)
        if curve['tight_speed_mps']>curve['gentle_speed_mps']:
            raise ValueError('Tight-turn speed exceeds gentle-turn speed')
        if curve.get('profile_file') is not None and not isinstance(curve['profile_file'],str):
            raise ValueError('profile_file must be a path or null')
    kf=data.get('planar_kf',{})
    if kf:
        if type(kf.get('enabled',False)) is not bool:
            raise ValueError('planar_kf.enabled must be boolean')
        for key in ('accel_sigma_mps2','meas_sigma_m','nis_threshold','max_predict_s'):
            v=kf.get(key)
            if type(v) not in (int,float) or not math.isfinite(v) or v<=0:
                raise ValueError('Invalid planar_kf setting: '+key)
        yaw_std=kf.get('imu_yaw_std_deg',3.)
        if type(yaw_std) not in (int,float) or not math.isfinite(yaw_std) or not 0<yaw_std<=180:
            raise ValueError('Invalid planar_kf setting: imu_yaw_std_deg')
        frames=kf.get('reacquire_frames',2)
        if type(frames) is not int or not 1<=frames<=10:
            raise ValueError('Invalid planar_kf setting: reacquire_frames')
    return data


CONTROL = load_control_config()
# The frozen observer still reads this key when constructing WhiteHeadSpeed.
CONTROL['tangent_tracking'] = {'fix_slack_m': CONTROL['guidance']['fix_slack_m']}
