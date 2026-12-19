# -*- coding: utf-8 -*-
"""共享运动学限幅（规划、回放替身、4.2 指令生成共用）。

上游规划只给"去哪"，下游只认速度级 Twist。如果没有一层统一的物理上限，
路径求出来的折线会被直接翻译成"瞬时 0.8 rad/s 原地转 + 全速直行"，
回放里就会出现一秒内几十度的航向跳变。本模块把四类平台的线速度、角速度、
线/角加速度和横向加速度集中到一张表：

* 地面 UGV/TANK 允许低速原地转向，但角速度与角加速度都有上限；
* 空中 PLANE 固定翼不允许原地转向，只能边飞边转；
* 空中 QUAV 可悬停换向，转弯半径由速度/角速度决定；
* 能力数值统一来自 config/platform_planning_profiles.json；角加速度、倒车速度和原地转向角速度也由补全汇总提供。

单位：米、秒、弧度。规划侧场景单位默认 1 单位 = 1 米（编成表 cell_size_m）。
"""
from dataclasses import dataclass, field, replace
import math
from typing import Optional
from functools import lru_cache
from collections import UserDict, OrderedDict
from enum import Enum

from interop.platform_profiles import profile_for


class _TrackedParams(UserDict):
    """Version normal mapping writes on the private canonical snapshot."""
    def __init__(self,values):
        self._revision=0
        self._token=object()
        super().__init__(values)

    def __setitem__(self,key,value):
        self.data[key]=value
        self._revision+=1

    def __delitem__(self,key):
        del self.data[key]
        self._revision+=1

    def clear(self):
        self.data.clear()
        self._revision+=1

    def __ior__(self,other):
        self.update(other)
        return self


@lru_cache(maxsize=5)
def _motion_profile(kind):
    from interop.profile_configuration import runtime_profile
    profile=dict(runtime_profile(kind))
    for section in ('planning','turning_rule'):
        profile[section]=_TrackedParams(profile[section])
    return profile


@dataclass(frozen=True)
class KinematicLimits:
    kind: str
    max_speed: float
    max_reverse_speed: float
    max_accel: float          # m/s^2
    max_decel: float          # m/s^2，正值
    max_yaw_rate: float       # rad/s
    max_yaw_accel: float      # rad/s^2
    max_lateral_accel: float  # m/s^2，转弯时的横向加速度上限
    min_turn_radius: float    # m
    can_pivot: bool           # 是否允许原地转向（差速地面平台）
    pivot_yaw_rate: float
    min_continuous_speed: float
    max_climb_rate: float
    max_descent_rate: float
    min_altitude_agl: Optional[float]
    max_altitude_agl: Optional[float]
    profile: dict = field(default=None,compare=False,repr=False)


@lru_cache(maxsize=512)
def _cached_limits(**fields):
    # Frozen values may be shared. The full calculated field set is the key,
    # so changing a profile or speed cannot reuse a stale set of limits.
    return KinematicLimits(**fields)


class _Missing(Enum):
    VALUE=0


_MISSING=_Missing.VALUE


def _environment_of(platform):
    if isinstance(platform, str):
        return ''
    value = getattr(platform, 'environment', None)
    if value is None:
        spec = getattr(platform, 'motion_spec', None) or {}
        value = spec.get('environment')
    return str(value or '').lower()


def _environment_factors(profile, environment):
    if not environment or environment == 'offroad':
        return None
    entries = profile.get('environment_profiles') or {}
    entry = entries.get(environment)
    if entry is None:
        return None
    return (float(entry.get('acceleration_factor', 1.0)),
            float(entry.get('deceleration_factor', 1.0)),
            float(entry.get('yaw_rate_factor', 1.0)),
            float(entry.get('lateral_acceleration_factor', 1.0)))


_LIMIT_FIELDS=('planning_speed_mps','min_turn_radius_ref_m','max_speed_mps',
    'max_acceleration_mps2','max_deceleration_mps2','max_reverse_speed_mps',
    'max_yaw_rate_rad_s','max_yaw_acceleration_rad_s2','max_lateral_acceleration_mps2',
    'pivot_yaw_rate_rad_s','can_pivot','max_climb_mps','max_descent_mps',
    'min_altitude_agl_m','max_altitude_agl_m')
_TURN_FIELDS=('radius_floor_m','speed_exponent','min_continuous_speed_mps')


class _LimitSpec:
    __slots__=('planning','turning','profile','environment')
    def __init__(self,planning,turning,profile,environment=None):
        self.profile=profile
        self.planning=tuple(planning.get(key,_MISSING) for key in _LIMIT_FIELDS)
        self.turning=tuple(turning.get(key,_MISSING) for key in _TURN_FIELDS)
        self.environment=environment


@lru_cache(maxsize=1024)
def _calculate_spec_limits(kind,speed,spec,environment=None):
    return replace(
        _calculate_limits(kind,speed,spec.planning,spec.turning,environment),
        profile=spec.profile)


_BOUND_LIMITS=OrderedDict()


def _bind_profile(limits,profile):
    # Equal kinematics may still have different envelopes or turn rules.
    # Retaining the profile also prevents identity reuse while cached.
    key=(id(profile),limits)
    cached=_BOUND_LIMITS.get(key)
    if cached is None:
        cached=replace(limits,profile=profile)
        if len(_BOUND_LIMITS)>=1024:
            _BOUND_LIMITS.popitem(last=False)
        _BOUND_LIMITS[key]=cached
    return cached



def _kind_of(platform):
    if isinstance(platform, str):
        return platform.upper()
    for attr in ('platform_class', 'kind'):
        value = getattr(platform, attr, None)
        if value:
            return str(value).upper()
    return ''


def _speed_of(platform, speed_mps):
    if speed_mps is not None:
        return max(float(speed_mps), 0.0)
    for attr in ('speed_mps', 'speed'):
        value = getattr(platform, attr, None)
        if value is not None:
            return max(float(value), 0.0)
    return 0.0


def _runtime_limits(kind, speed, profile, factors):
    # Runtime profiles share plain JSON dictionaries. Compare shallow snapshots
    # in C so edits still invalidate the spec without rebuilding field tuples.
    planning, rule = profile['planning'], profile['turning_rule']
    item = getattr(profile, '_limits', None)
    if item is None or item[0] != planning or item[1] != rule or item[2].profile is not profile:
        item = (planning.copy(), rule.copy(), _LimitSpec(planning, rule, profile))
        profile._limits = item
    return _calculate_spec_limits(kind, speed, item[2], factors)


def limits_for(platform, speed_mps=None):
    """Return motion limits from the canonical platform planning summary."""
    kind = _kind_of(platform)
    speed = _speed_of(platform, speed_mps)
    environment = _environment_of(platform)
    try:
        from interop.profile_configuration import runtime_profile
        profile = (runtime_profile(platform) if getattr(platform,'motion_spec',None)
                   else _motion_profile(kind or 'UGV'))
    except ValueError:
        if kind and str(kind).upper() not in ('', 'UGV', 'TANK', 'PLANE', 'QUAV'):
            raise
        profile = _motion_profile('UGV')
    planning = profile['planning']
    rule = profile['turning_rule']
    factors = _environment_factors(profile, environment)
    if hasattr(profile, '_limits'):
        return _runtime_limits(kind, speed, profile, factors)
    if isinstance(planning,_TrackedParams) and isinstance(rule,_TrackedParams):
        revision=(planning._revision,rule._token,rule._revision)
        cached=getattr(planning,'_limit_spec',None)
        if cached is None or cached[0]!=revision:
            cached=(revision,_LimitSpec(planning,rule,profile))
            planning._limit_spec=cached
        return _calculate_spec_limits(kind,speed,cached[1],factors)
    return _bind_profile(_calculate_limits(kind,speed,
        tuple(planning.get(key,_MISSING) for key in _LIMIT_FIELDS),
        tuple(rule.get(key,_MISSING) for key in _TURN_FIELDS),factors),profile)


@lru_cache(maxsize=1024)
def _calculate_limits(kind,speed,planning_values,turning_values,environment=None):
    planning={key:value for key,value in zip(_LIMIT_FIELDS,planning_values) if value is not _MISSING}
    rule={key:value for key,value in zip(_TURN_FIELDS,turning_values) if value is not _MISSING}
    behavior = dict(yaw_accel=float(planning['max_yaw_acceleration_rad_s2']),
                    pivot_yaw_rate=float(planning['pivot_yaw_rate_rad_s']))
    planning_speed = float(planning['planning_speed_mps'])
    reference_radius = float(planning['min_turn_radius_ref_m'])
    radius_floor = float(rule['radius_floor_m'])
    min_continuous = float(rule.get('min_continuous_speed_mps') or 0.0)
    radius_speed = max(speed, min_continuous)
    radius = max(radius_floor,
                 radius_speed / float(planning['max_yaw_rate_rad_s']),
                 radius_speed**2 / float(planning['max_lateral_acceleration_mps2']))
    yaw_rate = (
        radius_speed / radius
        if radius_speed > 1e-6 and radius > 1e-6
        else behavior['pivot_yaw_rate']
    )
    maximum=float(planning.get('max_speed_mps',planning_speed))
    max_speed = min(speed, maximum) if speed > 1e-6 else maximum
    max_accel=float(planning['max_acceleration_mps2'])
    max_decel=float(planning['max_deceleration_mps2'])
    yaw_cap=float(planning['max_yaw_rate_rad_s'])
    lateral_cap=float(planning['max_lateral_acceleration_mps2'])
    if environment is not None:
        accel_factor,decel_factor,yaw_factor,lateral_factor=environment
        max_accel*=accel_factor
        max_decel*=decel_factor
        yaw_cap*=yaw_factor
        lateral_cap*=lateral_factor
    return _cached_limits(
        kind=kind or 'UNKNOWN',
        max_speed=max_speed,
        max_reverse_speed=float(planning['max_reverse_speed_mps']),
        max_accel=max_accel,
        max_decel=max_decel,
        max_yaw_rate=max(0.05, min(yaw_rate,yaw_cap)),
        max_yaw_accel=behavior['yaw_accel'],
        max_lateral_accel=lateral_cap,
        min_turn_radius=radius,
        can_pivot=bool(planning['can_pivot']),
        pivot_yaw_rate=behavior['pivot_yaw_rate'],
        min_continuous_speed=min_continuous,
        max_climb_rate=float(planning.get('max_climb_mps') or 0.0),
        max_descent_rate=float(planning.get('max_descent_mps') or 0.0),
        min_altitude_agl=planning.get('min_altitude_agl_m'),
        max_altitude_agl=planning.get('max_altitude_agl_m'),
    )


def turn_radius_for(platform, speed_mps=None, margin=1.15):
    """路径圆角半径：不小于最小转弯半径，并留一点余量。"""
    limits = limits_for(platform, speed_mps)
    return limits.min_turn_radius * margin


def clamp_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def approach(current, target, max_delta):
    """以不超过 ``max_delta`` 的步长趋近目标。"""
    delta = float(target) - float(current)
    if delta > max_delta:
        return float(current) + max_delta
    if delta < -max_delta:
        return float(current) - max_delta
    return float(target)


def turn_toward(current, target, max_rate, dt):
    """一步最多转 ``max_rate * dt`` 弧度，返回（新航向, 实际角速度）。"""
    error = clamp_angle(float(target) - float(current))
    limit = max(0.0, float(max_rate)) * max(0.0, float(dt))
    if abs(error) <= limit or limit <= 1e-12:
        return clamp_angle(float(target)), (error / dt if dt > 1e-12 else 0.0)
    step = math.copysign(limit, error)
    return clamp_angle(float(current) + step), step / dt


def clamp_longitudinal_speed(platform, speed_mps):
    """Limit signed commands using the independent reverse capability."""
    limits=limits_for(platform)
    return max(-limits.max_reverse_speed,min(float(speed_mps),limits.max_speed))
