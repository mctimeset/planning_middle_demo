# -*- coding: utf-8 -*-
"""Load the project's canonical platform planning profiles."""

import json
import math
from copy import deepcopy
from functools import lru_cache
from pathlib import Path


PROFILE_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "platform_planning_profiles.json"
)

# The fixed-wing class maps to the document's FWUAV profile.
# The retired flying-wing class has no mapping and is no longer accepted.
CLASS_PROFILE_IDS = {
    "UGV": "UGV",
    "TANK": "MBT",
    "PLANE": "FWUAV",
    "QUAV": "QUAV",
}


def _restore_precision(payload):
    for pointer, precise in payload.pop('numeric_precision', {}).get('internal_values', {}).items():
        keys=pointer.split('/');node=payload
        for key in keys[:-1]:node=node[int(key)] if isinstance(node,list) else node[key]
        node[int(keys[-1]) if isinstance(node,list) else keys[-1]]=float(precise)
    return payload


@lru_cache(maxsize=1)
def _references_by_id():
    payload=_restore_precision(json.loads((PROFILE_PATH.parent/'platform_parameter_reference.json').read_text(encoding='utf8')))
    return {p['platform_id']:p for p in payload['platforms']}


@lru_cache(maxsize=1)
def _profiles_by_id():
    payload = _restore_precision(json.loads(PROFILE_PATH.read_text(encoding="utf-8")))
    profiles = {
        item["platform_id"]: item
        for item in payload["platforms"]
    }
    validate_profiles({
        kind: profiles[profile_id]
        for kind, profile_id in CLASS_PROFILE_IDS.items()
    })
    return profiles


def profile_for(platform_class):
    """Return a copy of the canonical profile for a project platform class."""
    class_name = str(platform_class or "").upper()
    profile_id = CLASS_PROFILE_IDS.get(class_name, class_name)
    try:
        profile = _profiles_by_id()[profile_id]
    except KeyError as error:
        raise ValueError("未知平台类别或参数画像: %s" % platform_class) from error
    result=deepcopy(profile)
    reference=_references_by_id()[profile_id]
    for key in ('basic_parameters','kinematic_parameters','supplementary_parameters'):
        result[key]=deepcopy(reference[key])
    # The completed planning table supplies previously empty motion fields.
    mappings={
        'max_reverse_speed':'planning.max_reverse_speed_mps','typical_speed':'planning.planning_speed_mps',
        'cruise_speed':'planning.planning_speed_mps','min_turn_radius':'planning.min_turn_radius_ref_m',
        'fixed_min_turn_radius':'turning_rule.radius_floor_m','trajectory_smoothing_radius':'planning.min_turn_radius_ref_m',
        'pivot_turn':'planning.can_pivot','pivot_center_radius':None,
        'max_grade_angle':'terrain.max_grade_deg','max_side_slope':'terrain.max_side_slope_deg',
        'max_obstacle_height':'terrain.max_obstacle_height_m','max_trench_width':'terrain.max_trench_width_m',
        'min_safe_speed':'turning_rule.min_continuous_speed_mps','min_flight_altitude':'planning.min_altitude_agl_m',
        'max_climb_rate':'planning.max_climb_mps','max_descent_rate':'planning.max_descent_mps',
        'max_climb_angle':'flight.max_climb_angle_deg','max_descent_angle':'flight.max_descent_angle_deg',
        **{k:'launch_recovery.'+k+suffix for k,suffix in (
            ('launch_speed','_mps'),('recovery_speed','_mps'),('takeoff_ground_roll','_m'),('landing_ground_roll','_m'),
            ('launch_acceleration_distance','_m'),('recovery_approach_distance','_m'),('launch_site_length','_m'),
            ('recovery_site_length','_m'),('takeoff_landing_area_length','_m'),('takeoff_landing_area_width','_m'))}}
    for key,record in result['kinematic_parameters'].items():
        if record['value'] is not None or record.get('status')=='not_applicable':continue
        if key=='turn_diameter':value=result['planning']['min_turn_radius_ref_m']*2
        elif key=='pivot_center_radius' and result['planning']['can_pivot']:value=0
        elif key in mappings and mappings[key]:
            section,name=mappings[key].split('.')
            if name not in result.get(section,{}):continue
            value=result[section][name]
        else:continue
        record.update(value=value,status='available')
    e=result['envelope']
    e['footprint_radius_m']=math.hypot(e['length_m'],e['width_m'])/2+e['horizontal_margin_m']
    from .fused_parameters import configure
    configure(result)
    from .profile_configuration import binding
    for section in ('basic_parameters','kinematic_parameters','supplementary_parameters'):
        for key,record in result[section].items():
            target=binding(class_name,section+'.'+key)
            if target!=section+'.'+key:
                group,field=target.split('.',1)
                if field in result.get(group,{}):
                    record.update(value=result[group][field],status='available',configuration_source='fusion-20261210')
    return result


def physical_for(platform_class, profile=None):
    profile=profile or profile_for(platform_class)
    return dict(model=profile['model'],platform_id=profile['platform_id'],mass_kg=profile.get('physical',{}).get('mass_kg'),task_function=deepcopy(profile.get('task_function',{})),
        **{section:{k:record['value'] for k,record in profile[section].items()}
           for section in ('basic_parameters','kinematic_parameters','supplementary_parameters')})


def editor_profiles(overrides=None):
    """One server-owned four-class catalog, shared by new/live/replay editors."""
    from .message import PHYSICAL_PROFILE_DEFAULTS, CLASS_BASE_PROFILE
    result={}
    for kind in CLASS_PROFILE_IDS:
        from .profile_configuration import resolved_profile, binding, CLASS_NAMES
        profile=resolved_profile(kind,overrides);reference=_references_by_id()[CLASS_PROFILE_IDS[kind]]
        result[kind]=dict(model=profile['model'],name=profile['platform_name'],
            motion=motion_spec_for(kind,profile),envelope=profile['envelope'],
            speed_mps=profile['planning']['planning_speed_mps'],
            endurance_s=profile['planning']['mission_time_budget_s'],
            payload=CLASS_BASE_PROFILE[kind]['payload'],
            sensor=deepcopy(PHYSICAL_PROFILE_DEFAULTS[kind]['sensor_spec']),
            configuration_note=profile['model_configuration_note'],
            parameters=[dict(key=section+'.'+key,name=r['name'],value=r['value'],unit=r.get('unit'),
                             status=r['status'],value_type=r.get('value_type'))
                        for section in ('basic_parameters','kinematic_parameters','supplementary_parameters')
                        for key,r in profile[section].items()])
    summary=_restore_precision(json.loads((PROFILE_PATH.parent/'platform_planning_summary.json').read_text(encoding='utf8')))
    for kind,entry in result.items():
        profile=resolved_profile(kind,overrides)
        for field in summary['fields']:
            section,key=field['key'].split('.')
            if section in profile and key in profile[section]:
                entry['parameters'].append(dict(key='planning_summary.'+field['key'],name=field['name'],unit=field['unit'],value=profile[section][key],status='available',value_type='boolean' if type(profile[section][key]) is bool else 'number'))
        entry['name']=CLASS_NAMES[kind]
        for row in entry['parameters']:row['edit_key']=binding(kind,row['key'])
    from .fused_parameters import editor_rows
    for kind,entry in result.items():
        entry['parameters']=editor_rows(kind,resolved_profile(kind,overrides))
        entry['range']=deepcopy(resolved_profile(kind,overrides)['range'])
        entry['sensor']['channels']=deepcopy(resolved_profile(kind,overrides)['task_function'])
    return result


def planning_for(platform_class):
    return dict(profile_for(platform_class)["planning"])


def turning_rule_for(platform_class):
    return dict(profile_for(platform_class)["turning_rule"])


def envelope_for(platform_class):
    return dict(profile_for(platform_class)["envelope"])


PROVENANCE_SOURCES = ('sim_default', 'measured', 'manual_calibration_pending')


def parameter_source(profile, key):
    """Resolve one planning/turning parameter's provenance label."""
    record = profile.get('parameter_provenance') or {}
    entry = (record.get('overrides') or {}).get(key)
    source = (entry or {}).get('source') if isinstance(entry, dict) else entry
    if source is None:
        source = record.get('default', 'sim_default')
    if source not in PROVENANCE_SOURCES:
        raise ValueError('未知参数来源标注: %s (%s)' % (source, key))
    return source


def braking_distance_m(profile):
    planning = profile['planning']
    return (float(planning['max_speed_mps']) ** 2
            / (2.0 * float(planning['max_deceleration_mps2'])))


def _turn_radius_at(profile, speed):
    planning = profile['planning']
    rule = profile['turning_rule']
    return max(
        float(rule['radius_floor_m']),
        float(planning['min_turn_radius_ref_m'])
        * pow(max(speed, float(rule.get('min_continuous_speed_mps') or 0.0))
              / float(planning['planning_speed_mps']),
              float(rule['speed_exponent'])))


def validate_profiles(profiles=None, *, tol=1e-6, cross_platform=True,
                      strict_reference=False):
    """Assert cross-platform direction and per-profile kinematic coherence.

    ``profiles`` maps project class names (UGV/TANK/PLANE/QUAV) to resolved
    profile dicts; defaults to the canonical configuration. Raises ValueError
    listing every violated invariant so a bad load fails loudly.
    ``cross_platform=False`` checks only the given class snapshots.
    Reference radii remain authored configuration; runtime kinematics derives
    the effective radius from speed, yaw and lateral-acceleration caps.
    ``strict_reference=True`` additionally audits the reference-radius formula.
    """
    if profiles is None:
        profiles = {kind: profile_for(kind) for kind in CLASS_PROFILE_IDS}
    errors = []
    ground = ('UGV', 'TANK')
    for kind, profile in profiles.items():
        separation = profile.get('separation', {})
        for field in ('horizontal_m', 'vertical_m', 'rotor_margin_m', 'wait_timeout_s'):
            if field in separation:
                value = separation[field]
                if (type(value) not in (int, float) or not math.isfinite(value)
                        or value <= 0):
                    errors.append('%s: separation.%s must be positive and finite' % (kind, field))
        if 'allow_vertical_layers' in separation and type(separation['allow_vertical_layers']) is not bool:
            errors.append('%s: separation.allow_vertical_layers must be boolean' % kind)
        planning = profile.get('planning') or {}
        rule = profile.get('turning_rule') or {}
        try:
            v_plan = float(planning['planning_speed_mps'])
            v_max = float(planning['max_speed_mps'])
            accel = float(planning['max_acceleration_mps2'])
            decel = float(planning['max_deceleration_mps2'])
            yaw_cap = float(planning['max_yaw_rate_rad_s'])
            lateral = float(planning['max_lateral_acceleration_mps2'])
        except (KeyError, TypeError, ValueError) as error:
            errors.append('%s: 缺少或非法运动参数 (%s)' % (kind, error))
            continue
        if not all(math.isfinite(v) and v > 0
                   for v in (v_plan, v_max, accel, decel, yaw_cap, lateral)):
            errors.append('%s: 运动参数须为正数' % kind)
            continue
        if not 0 <= float(rule.get('min_continuous_speed_mps') or 0.0) <= v_plan <= v_max:
            errors.append('%s: 速度须满足 最低持续≤任务选定≤极速' % kind)
        radius_fields = ('radius_floor_m', 'speed_exponent')
        if (not all(math.isfinite(float(rule.get(key, 0)))
                    and float(rule.get(key, 0)) > 0 for key in radius_fields)
                or not math.isfinite(float(planning.get('min_turn_radius_ref_m', 0)))
                or float(planning.get('min_turn_radius_ref_m', 0)) <= 0):
            errors.append('%s: 转弯半径和速度指数须为正有限数值' % kind)
            continue
        radius_max = _turn_radius_at(profile, v_max)
        can_pivot = bool(planning.get('can_pivot'))
        if strict_reference and not can_pivot and v_max / radius_max > yaw_cap + tol:
            errors.append('%s: 极速所需偏航角速度 %.4f 超过上限 %.4f（转弯半径/角速度不自洽）'
                          % (kind, v_max / radius_max, yaw_cap))
        effective_radius = max(radius_max, v_max / yaw_cap) if can_pivot else radius_max
        if strict_reference and v_max * v_max / effective_radius > lateral + tol:
            errors.append('%s: 极速转弯横向加速度 %.3f 超过上限 %.3f（半径/横向能力不自洽）'
                          % (kind, v_max * v_max / effective_radius, lateral))
        for env_name, entry in (profile.get('environment_profiles') or {}).items():
            for field in ('acceleration_factor', 'deceleration_factor',
                          'yaw_rate_factor', 'lateral_acceleration_factor'):
                factor = float(entry.get(field, 1.0))
                if not 0 < factor <= 1.0 + tol:
                    errors.append('%s: 环境档 %s.%s=%s 须位于 (0,1]（城市能力不得高于基准档）'
                                  % (kind, env_name, field, factor))
        record = profile.get('parameter_provenance') or {}
        if record.get('default', 'sim_default') not in PROVENANCE_SOURCES:
            errors.append('%s: 非法默认来源标注 %r' % (kind, record.get('default')))
        for key, entry in (record.get('overrides') or {}).items():
            source = entry.get('source') if isinstance(entry, dict) else entry
            if source not in PROVENANCE_SOURCES:
                errors.append('%s: %s 来源标注非法 %r' % (kind, key, source))
    if cross_platform and all(kind in profiles for kind in ground + ('QUAV',)):
        rotor = profiles['QUAV']['planning']
        for kind in ground:
            if float(rotor['planning_speed_mps']) <= float(
                    profiles[kind]['planning']['max_speed_mps']):
                errors.append('旋翼巡航速度须大于 %s 极速' % kind)
        tank = profiles['TANK']['planning']
        ugv = profiles['UGV']['planning']
        if float(tank['max_speed_mps']) >= float(rotor['planning_speed_mps']):
            errors.append('履带平台极速须低于旋翼巡航速度')
        if float(tank['max_acceleration_mps2']) >= float(ugv['max_acceleration_mps2']):
            errors.append('坦克加速能力须差于轻型 UGV')
        if float(tank['max_yaw_rate_rad_s']) > float(ugv['max_yaw_rate_rad_s']) + tol:
            errors.append('坦克转向角速度上限须不高于轻型 UGV')
        tank_brake = braking_distance_m(profiles['TANK'])
        for kind, profile in profiles.items():
            if kind not in ground or kind == 'TANK':
                continue
            if braking_distance_m(profile) >= tank_brake:
                errors.append('坦克制动距离须为地面平台最长（%s 不满足）' % kind)
    if errors:
        raise ValueError('平台画像校验失败: ' + '；'.join(errors))
    return True


def motion_spec_for(platform_class, profile=None):
    """Project the canonical document into the existing 4.2 motion fields."""
    profile = profile or profile_for(platform_class)
    planning = profile["planning"]
    turning = profile["turning_rule"]
    planning_speed = float(planning["planning_speed_mps"])
    reference_radius = float(planning["min_turn_radius_ref_m"])
    radius_floor = float(turning["radius_floor_m"])
    min_continuous = float(turning.get("min_continuous_speed_mps") or 0.0)
    speed_exponent = float(turning["speed_exponent"])
    result = {
        "planning_speed_mps": planning_speed,
        "max_speed_mps": float(planning.get('max_speed_mps', planning_speed)),
        "min_speed_mps": min_continuous,
        "max_accel_mps2": float(planning["max_acceleration_mps2"]),
        "max_deceleration_mps2": float(planning["max_deceleration_mps2"]),
        "max_yaw_rate_rad_s": float(planning["max_yaw_rate_rad_s"]),
        "min_turn_radius_m": reference_radius,
        "radius_floor_m": radius_floor,
        "speed_exponent": speed_exponent,
        "max_climb_rate_mps": float(planning.get("max_climb_mps") or 0.0),
        "max_descent_rate_mps": float(planning.get("max_descent_mps") or 0.0),
        "min_altitude_agl_m": (
            None
            if planning.get("min_altitude_agl_m") is None
            else float(planning["min_altitude_agl_m"])
        ),
        "max_altitude_m": (
            0.0
            if planning.get("max_altitude_agl_m") is None
            else float(planning["max_altitude_agl_m"])
        ),
        "mission_time_budget_s": float(planning["mission_time_budget_s"]),
        "mission_path_budget_m": float(planning["mission_path_budget_m"]),
        "can_stop_on_route": bool(planning["can_stop_on_route"]),
        "envelope": dict(profile["envelope"]),
    }
    result.update(max_reverse_speed_mps=planning['max_reverse_speed_mps'],
                  max_yaw_acceleration_rad_s2=planning['max_yaw_acceleration_rad_s2'],
                  max_lateral_acceleration_mps2=planning['max_lateral_acceleration_mps2'],
                  pivot_yaw_rate_rad_s=planning['pivot_yaw_rate_rad_s'],can_pivot=planning['can_pivot'])
    for section in ('terrain','flight','launch_recovery'):
        if section in profile:result[section]=deepcopy(profile[section])
    result.update(range_based=True, parameter_revision=profile.get('parameter_revision'),
        max_range_m=profile['range']['max_range_m'], hover_range_factor=profile['range']['hover_range_factor'],
        mass_kg=profile['physical']['mass_kg'], task_function=deepcopy(profile['task_function']))
    return result
