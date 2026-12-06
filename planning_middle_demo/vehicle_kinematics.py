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
from dataclasses import dataclass, field
import math
from typing import Optional
from functools import lru_cache

from interop.platform_profiles import profile_for


@lru_cache(maxsize=5)
def _motion_profile(kind):
    return profile_for(kind)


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


def limits_for(platform, speed_mps=None):
    """Return motion limits from the canonical platform planning summary."""
    kind = _kind_of(platform)
    speed = _speed_of(platform, speed_mps)
    try:
        from interop.profile_configuration import runtime_profile
        profile = runtime_profile(platform if kind else 'UGV')
    except ValueError:
        if kind and str(kind).upper() not in ('', 'UGV', 'TANK', 'PLANE', 'QUAV'):
            raise
        profile = _motion_profile('UGV')
    planning = profile['planning']
    rule = profile['turning_rule']
    behavior = dict(yaw_accel=float(planning['max_yaw_acceleration_rad_s2']),
                    pivot_yaw_rate=float(planning['pivot_yaw_rate_rad_s']))
    planning_speed = float(planning['planning_speed_mps'])
    reference_radius = float(planning['min_turn_radius_ref_m'])
    radius_floor = float(rule['radius_floor_m'])
    min_continuous = float(rule.get('min_continuous_speed_mps') or 0.0)
    radius_speed = max(speed, min_continuous)
    radius = max(
        radius_floor,
        reference_radius
        * pow(radius_speed / planning_speed, float(rule['speed_exponent'])),
    )
    yaw_rate = (
        radius_speed / radius
        if radius_speed > 1e-6 and radius > 1e-6
        else behavior['pivot_yaw_rate']
    )
    maximum=float(planning.get('max_speed_mps',planning_speed))
    max_speed = min(speed, maximum) if speed > 1e-6 else maximum
    return KinematicLimits(
        profile=profile,
        kind=kind or 'UNKNOWN',
        max_speed=max_speed,
        max_reverse_speed=float(planning['max_reverse_speed_mps']),
        max_accel=float(planning['max_acceleration_mps2']),
        max_decel=float(planning['max_deceleration_mps2']),
        max_yaw_rate=max(0.05, min(yaw_rate,float(planning['max_yaw_rate_rad_s']))),
        max_yaw_accel=behavior['yaw_accel'],
        max_lateral_accel=float(planning['max_lateral_acceleration_mps2']),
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
