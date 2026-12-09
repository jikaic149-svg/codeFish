"""PC visual/speed settings. Angle PID gains belong to the S3 configuration."""
import json
import math
from pathlib import Path


def load_control_config():
    data = json.loads((Path(__file__).resolve().parents[1]/'configs/control.json').read_text(encoding='utf-8'))
    if data.get('speed_feedback_source','body_center') not in ('white_head_forward','body_center'):
        raise ValueError('Unknown speed feedback source')
    for group in ('model','speed','guidance'):
        for key,value in data[group].items():
            if group=='speed' and key=='profile_file':
                if value is not None and (not isinstance(value,str) or not value.strip()):
                    raise ValueError('Speed profile_file must be a path or null')
                continue
            if type(value) not in (int,float) or not math.isfinite(value) or value<0:
                raise ValueError(f'Invalid control setting: {group}.{key}')
    if (not 0<data['feedback_max_age_s']<=1 or not 0<=data.get('camera_latency_s',.3)<=2 or data['speed']['reference_mps']<=0
            or not 0<data['model']['confidence']<1 or data['model']['imgsz']<32
            or not 0<data['guidance']['min_lookahead_m']<=data['guidance']['lookahead_m']
            or not 0<data['guidance'].get('heading_reference_rate_deg_s',35)<=180
            or not 0<data['guidance'].get('rejoin_exit_m',.08)<data['guidance'].get('rejoin_enter_m',.15)
            or not 0<data['guidance'].get('rejoin_heading_deg',20)<90
            or not 0<=data['guidance'].get('max_curve_heading_deg',22)<=45
            or not 0<data['guidance'].get('curve_speed_ratio',.68)<=1
            or data['guidance']['min_speed_mps']>data['guidance']['cruise_speed_mps']):
        raise ValueError('Invalid model or control ranges')
    curve=data.get('curve_speed',{})
    tracking=data['tangent_tracking']
    for key in ('capture_length_m','turn_budget_rps','fix_speed_mps','fix_slack_m',
                'lateral_damping_s','curvature_lead_m'):
        v=tracking.get(key)
        if (type(v) not in (int,float) or not math.isfinite(v) or v<0
                or (v==0 and key in ('capture_length_m','turn_budget_rps','fix_speed_mps'))):
            raise ValueError('Invalid tangent tracking setting: '+key)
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
    p1=data.get('phase1_guidance',{})
    if p1:
        if type(p1.get('enabled',False)) is not bool or type(p1.get('adaptive_rounding',True)) is not bool:
            raise ValueError('phase1_guidance flags must be boolean')
        for key in ('min_turn_radius_m','straight_speed_mps','curve_speed_mps','decouple_curvature_per_m',
                    'prop_cut_lookahead_m','decouple_heading_deg','decouple_cross_track_m','reverse_decel_mps2',
                    'heading_lookahead_s','lookahead_speed_min_mps','lookahead_speed_max_mps'):
            v=p1.get(key)
            if type(v) not in (int,float) or not math.isfinite(v) or v<=0:
                raise ValueError('Invalid phase1_guidance setting: '+key)
        if p1['curve_speed_mps']>p1['straight_speed_mps'] or p1['lookahead_speed_min_mps']>p1['lookahead_speed_max_mps']:
            raise ValueError('Invalid phase1_guidance speed bounds')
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
