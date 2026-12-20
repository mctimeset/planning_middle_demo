"""Validated class configuration snapshots using the existing parameter keys."""
import json
import math
from copy import deepcopy
from functools import lru_cache

CLASS_NAMES={'UGV':'无人履带战车','TANK':'重型主战坦克','PLANE':'中小型固定翼无人机','QUAV':'小型四旋翼无人机'}
MOTION_PATHS={
 'max_range_m':('range','max_range_m'),'hover_range_factor':('range','hover_range_factor'),'mass_kg':('physical','mass_kg'),
 'max_speed_mps':('planning','max_speed_mps'),'planning_speed_mps':('planning','planning_speed_mps'),
 'min_speed_mps':('turning_rule','min_continuous_speed_mps'),
 'max_accel_mps2':('planning','max_acceleration_mps2'),'max_deceleration_mps2':('planning','max_deceleration_mps2'),
 'max_yaw_rate_rad_s':('planning','max_yaw_rate_rad_s'),'min_turn_radius_m':('planning','min_turn_radius_ref_m'),
 'radius_floor_m':('turning_rule','radius_floor_m'),'speed_exponent':('turning_rule','speed_exponent'),
 'max_climb_rate_mps':('planning','max_climb_mps'),'max_descent_rate_mps':('planning','max_descent_mps'),
 'min_altitude_agl_m':('planning','min_altitude_agl_m'),'max_altitude_m':('planning','max_altitude_agl_m'),
 'mission_time_budget_s':('planning','mission_time_budget_s'),'mission_path_budget_m':('planning','mission_path_budget_m'),
 'max_reverse_speed_mps':('planning','max_reverse_speed_mps'),
 'max_yaw_acceleration_rad_s2':('planning','max_yaw_acceleration_rad_s2'),
 'max_lateral_acceleration_mps2':('planning','max_lateral_acceleration_mps2'),
 'pivot_yaw_rate_rad_s':('planning','pivot_yaw_rate_rad_s'),'can_pivot':('planning','can_pivot'),
 'can_stop_on_route':('planning','can_stop_on_route')}
ALIASES={'max_forward_speed':'planning.max_speed_mps','max_horizontal_speed':'planning.max_speed_mps',
 'max_reverse_speed':'planning.max_reverse_speed_mps','typical_speed':'planning.planning_speed_mps',
 'cruise_speed':'planning.planning_speed_mps','min_turn_radius':'planning.min_turn_radius_ref_m',
 'fixed_min_turn_radius':'turning_rule.radius_floor_m','trajectory_smoothing_radius':'planning.min_turn_radius_ref_m',
 'pivot_turn':'planning.can_pivot','min_safe_speed':'turning_rule.min_continuous_speed_mps',
 'min_flight_altitude':'planning.min_altitude_agl_m','max_altitude':'planning.max_altitude_agl_m',
 'max_climb_rate':'planning.max_climb_mps','max_descent_rate':'planning.max_descent_mps',
 'max_climb_angle':'flight.max_climb_angle_deg','max_descent_angle':'flight.max_descent_angle_deg',
 'max_yaw_rate':'planning.max_yaw_rate_rad_s','max_speed_avoidance':'flight.max_speed_avoidance_mps',
 'max_grade_angle':'terrain.max_grade_deg','max_side_slope':'terrain.max_side_slope_deg',
 'max_obstacle_height':'terrain.max_obstacle_height_m','max_trench_width':'terrain.max_trench_width_m'}
ALIASES.update({key:'launch_recovery.'+key+suffix for key,suffix in (
 ('launch_speed','_mps'),('recovery_speed','_mps'),('takeoff_ground_roll','_m'),('landing_ground_roll','_m'),
 ('launch_acceleration_distance','_m'),('recovery_approach_distance','_m'),('launch_site_length','_m'),
 ('recovery_site_length','_m'),('takeoff_landing_area_length','_m'),('takeoff_landing_area_width','_m'))})

def binding(kind,key):
    if key.startswith('planning_summary.'):return key[len('planning_summary.'):]
    if key.startswith('kinematic_parameters.'):
        return ALIASES.get(key.split('.')[1],key)
    if key.startswith('basic_parameters.') and key.split('.')[1] in ('vehicle_mass','combat_mass','max_takeoff_mass','equipped_mass'):return 'physical.mass_kg'
    if key.startswith('basic_parameters.') and key.split('.')[1] in ('max_driving_range','operational_range','max_range','max_flight_distance'):return 'range.max_range_m'
    sizes={'length':'length_m','overall_length':'length_m','width':'width_m','wingspan':'width_m','height':'height_m'}
    if key.startswith('basic_parameters.') and key.split('.')[1] in sizes:
        return 'envelope.'+sizes[key.split('.')[1]]
    return key

def _get(profile,key):
    section,name=key.split('.',1);value=profile[section][name]
    return value.get('value') if isinstance(value,dict) and 'value' in value else value

def _put(profile,key,value):
    section,name=key.split('.',1)
    if isinstance(profile[section].get(name),dict) and 'value' in profile[section][name]:
        profile[section][name].update(value=value,status='available' if value is not None else 'unavailable')
    else:profile[section][name]=value

@lru_cache(maxsize=128)
def _resolve(kind,encoded):
    from .platform_profiles import profile_for
    profile=profile_for(kind);changes={binding(kind,k):v for k,v in json.loads(encoded).items()}
    valid={f'{s}.{k}' for s in (
        'basic_parameters','kinematic_parameters','supplementary_parameters',
        'planning','turning_rule','envelope','terrain','flight',
        'launch_recovery','environment_profiles','parameter_provenance',
        'physical','range','task_function') for k in profile.get(s,{})}
    for key,value in changes.items():
        key=binding(kind,key)
        if key not in valid or key=='envelope.footprint_radius_m':raise ValueError('未知或派生的平台参数：'+key)
        old=_get(profile,key)
        if value is None:
            if old is not None:raise ValueError('参数不能为空：'+key)
        elif type(old) is bool:
            if type(value) is not bool:raise ValueError('参数须为布尔值：'+key)
        elif isinstance(old,(int,float)) or (old is None and type(value) in (int,float)):
            if type(value) not in (int,float) or not math.isfinite(value) or (value<0 and not key.endswith('upper_min_pitch_deg')):raise ValueError('参数须为非负有限数：'+key)
        elif not isinstance(value,str) or len(value)>300:raise ValueError('参数文本格式无效：'+key)
        _put(profile,key,value)
    # Reference rows and collision/motion rows share a single edited value.
    for section in ('basic_parameters','kinematic_parameters','supplementary_parameters'):
        for key,record in profile[section].items():
            dest=binding(kind,section+'.'+key)
            if dest in changes:
                record.update(value=_get(profile,dest),status='available')
    if 'planning.min_turn_radius_ref_m' in changes:
        profile['turning_rule']['turn_diameter_ref_m']=2*profile['planning']['min_turn_radius_ref_m']
        if 'turn_diameter' in profile['kinematic_parameters']:
            profile['kinematic_parameters']['turn_diameter']['value']=profile['turning_rule']['turn_diameter_ref_m']
    from .fused_parameters import configure
    configure(profile)
    e=profile['envelope'];p=profile['planning'];r=profile['turning_rule']
    if any(e[k]<=0 for k in ('length_m','width_m','height_m')):raise ValueError('平台长宽高须大于0')
    e['footprint_radius_m']=math.hypot(e['length_m'],e['width_m'])/2+e['horizontal_margin_m']
    for key in ('planning_speed_mps','max_speed_mps','max_acceleration_mps2','max_deceleration_mps2','max_yaw_rate_rad_s','max_yaw_acceleration_rad_s2','max_lateral_acceleration_mps2','mission_time_budget_s','mission_path_budget_m'):
        if p[key]<=0:raise ValueError('运动参数须大于0：'+key)
    if r['speed_exponent']<=0 or p['min_turn_radius_ref_m']<=0:raise ValueError('转弯半径与速度指数须大于0')
    if not 0<=r['min_continuous_speed_mps']<=p['planning_speed_mps']<=p['max_speed_mps']:raise ValueError('速度应满足最低持续速度≤任务选定速度≤最高速度')
    if (p.get('min_altitude_agl_m') or 0)>(p.get('max_altitude_agl_m') or 0):raise ValueError('最低高度不能超过最高高度')
    if profile['range']['max_range_m']<=0 or profile['physical']['mass_kg']<=0:raise ValueError('质量与最大里程须大于0')
    if not 0<=profile['range']['hover_range_factor']<=1:raise ValueError('悬停系数须在0到1之间')
    if profile['task_function'].get('upper_min_pitch_deg',0)>profile['task_function'].get('upper_max_pitch_deg',90):raise ValueError('俯仰角范围无效')
    for key,value in profile['task_function'].items():
        if key.endswith('_count') and (type(value) is not int or value<0):raise ValueError('弹药数量须为非负整数')
        if '_fov_' in key and not 0<value<=360:raise ValueError('摄像机视角须在0到360度之间')
    if changes:
        from .platform_profiles import validate_profiles
        validate_profiles({kind: profile},cross_platform=False)
    return profile

def resolved_profile(kind,overrides=None):
    if overrides is not None and (not isinstance(overrides,dict) or not isinstance(overrides.get(kind,{}),dict)):
        raise ValueError('平台类别配置须为参数对象')
    return _resolve(kind,json.dumps((overrides or {}).get(kind,{}) or {},sort_keys=True,ensure_ascii=False))

class _RuntimeProfile(dict):
    # Private computed data stays out of configuration and JSON snapshots.
    _limits = None


@lru_cache(maxsize=128)
def _runtime_resolved(kind,encoded,environment=''):
    from .platform_profiles import profile_for
    spec=json.loads(encoded);profile=_RuntimeProfile(profile_for(kind))
    for field,(section,key) in MOTION_PATHS.items():
        if field in spec:profile[section][key]=spec[field]
    for section in ('envelope','terrain','flight','launch_recovery','task_function'):
        if section in spec:profile[section].update(spec[section])
    if 'envelope' in spec:
        shape = profile['envelope']
        shape['footprint_radius_m'] = (math.hypot(shape['length_m'], shape['width_m']) / 2
                                       + shape['horizontal_margin_m'])
    if environment:profile['environment']=environment
    return profile

def runtime_profile(platform):
    """One resolved snapshot per instance; no database reload in motion ticks."""
    from .platform_profiles import profile_for
    if isinstance(platform,str):return _resolve(platform,'{}')
    spec=getattr(platform,'motion_spec',None) or {}
    kind=getattr(platform,'platform_class',None) or getattr(platform,'kind','UGV')
    environment=str(getattr(platform,'environment',None) or spec.get('environment') or '').lower()
    if not spec:return _runtime_resolved(kind,'{}',environment) if environment else _resolve(kind,'{}')
    cached=getattr(platform,'_runtime_profile',None)
    if cached and cached[0] is spec and cached[2]==environment:return cached[1]
    relevant={k:v for k,v in spec.items() if k in MOTION_PATHS or k in ('envelope','terrain','flight','launch_recovery','task_function')}
    profile=_runtime_resolved(kind,json.dumps(relevant,sort_keys=True),environment)
    if spec:platform._runtime_profile=(spec,profile,environment)
    return profile

def apply_configuration(formation,overrides):
    from .platform_profiles import CLASS_PROFILE_IDS
    if not isinstance(overrides,dict) or set(overrides)-set(CLASS_PROFILE_IDS):raise ValueError('平台类别配置格式无效')
    result=deepcopy(formation);profiles={kind:resolved_profile(kind,overrides) for kind in overrides}
    if result.get('meta') is not None and not isinstance(result['meta'],dict):raise ValueError('编成元数据须为对象')
    result.setdefault('meta',{})['platform_parameter_overrides']=deepcopy(overrides)
    result['meta']['platform_parameter_revision']='fusion-20261210'
    for unit in result['formation']['units']:
        kind=unit['platform_class']
        if kind not in profiles:continue
        p=profiles[kind]['planning'];low=profiles[kind]['turning_rule']['min_continuous_speed_mps']
        explicit={binding(kind,k):v for k,v in overrides[kind].items()}
        if 'planning.planning_speed_mps' in explicit:unit['speed_mps']=p['planning_speed_mps']
        unit['speed_mps']=max(low,min(float(unit.get('speed_mps',p['planning_speed_mps'])),p['max_speed_mps']))
        if 'planning.mission_time_budget_s' in explicit:unit['endurance_s']=p['mission_time_budget_s']
    return result
