"""Shared simulation motion and mission accounting, in metres and seconds."""
import math
from dataclasses import dataclass
from functools import lru_cache

from interop.platform_profiles import profile_for
from vehicle_kinematics import approach, clamp_angle, limits_for


class ConstraintViolation(ValueError):
    pass


@dataclass
class MissionBudget:
    time_limit: float
    path_limit: float
    used_time: float = 0.0
    used_path: float = 0.0
    last_end: float = None
    exhausted: str = None
    hover_rate_mps: float = 0.0
    actual_path_m: float = 0.0
    hover_path_m: float = 0.0
    airborne: bool = False

    def charge(self, end_s, before, after, commit=True):
        elapsed = max(0.0, end_s - (self.last_end if self.last_end is not None else end_s))
        distance = math.dist(before[:3], after[:3])
        hovering = (self.hover_rate_mps*elapsed if distance<=1e-6 and min(before[2],after[2])>1e-6 else 0.0)
        charged = distance + hovering
        reason = ('mission_time_budget_exceeded' if self.used_time + elapsed > self.time_limit + 1e-7
                  else 'mission_path_budget_exceeded' if self.used_path + charged > self.path_limit + 1e-7
                  else None)
        if reason:
            if commit:
                self.exhausted = reason
            raise ConstraintViolation(reason)
        if not commit:
            return
        self.used_time += elapsed
        self.used_path += charged
        self.actual_path_m += distance
        self.hover_path_m += hovering
        self.airborne = after[2]>1e-6
        self.last_end = end_s

    def pause_until(self, end_s, *, commit=True):
        """Advance cooperative waiting; airborne hovering consumes equivalent range."""
        if self.exhausted:
            if commit:
                self.last_end = (float(end_s) if self.last_end is None
                                 else max(float(self.last_end), float(end_s)))
            return
        if self.last_end is not None and self.airborne and self.hover_rate_mps:
            amount=max(0.,float(end_s)-self.last_end)*self.hover_rate_mps
            if self.used_path+amount>self.path_limit+1e-7:
                reason = 'mission_path_budget_exceeded'
                if commit:
                    self.exhausted = reason
                raise ConstraintViolation(reason)
            if commit:
                self.used_path += amount
                self.hover_path_m += amount
        if not commit:
            return
        if self.last_end is None:
            self.last_end = float(end_s)
        else:
            self.last_end = max(float(self.last_end), float(end_s))

    def finish_recovery(self, end_s):
        """Advance a closed recovery endpoint without simulating more flight."""
        self.last_end = (float(end_s) if self.last_end is None
                         else max(float(self.last_end), float(end_s)))

    def snapshot(self):
        return dict(used_time_s=self.used_time, used_path_m=self.used_path, actual_path_m=self.actual_path_m, hover_path_m=self.hover_path_m,
                    remaining_time_s=max(0.0, self.time_limit-self.used_time),
                    remaining_path_m=max(0.0, self.path_limit-self.used_path),
                    exhausted=self.exhausted)


def envelope(platform):
    from interop.profile_configuration import runtime_profile
    profile = runtime_profile(platform)
    if isinstance(platform, str):
        return profile['envelope']
    cached = getattr(platform, '_runtime_envelope_cache', None)
    if cached is not None and cached[0] is profile:
        return cached[1]
    value = profile['envelope']
    try:
        platform._runtime_envelope_cache = (profile, value)
    except (AttributeError, TypeError):
        pass
    return value


def altitude_clearance(kind, altitude):
    e = envelope(kind)
    return float(altitude) - float(e['height_m'])/2 - float(e['vertical_margin_m'])


def line_step(v, vmax, accel, decel, remaining, dt):
    """Integrate distance and speed, including exact accelerate/brake switches."""
    moved = 0.0
    for _ in range(12):
        distance = max(0.0, remaining-moved)
        if dt < 1e-10 or distance < 1e-9:
            return moved, 0.0 if distance < 1e-9 else v
        stop = v*v/(2*decel)
        if stop >= distance-1e-9:
            duration = min(dt, v/decel) if v > 1e-9 else dt
            next_v = max(0.0, v-decel*duration)
        else:
            peak = math.sqrt(max(0.0, (2*accel*decel*distance + decel*v*v)/(accel+decel)))
            target = min(vmax, peak)
            if v < target-1e-9:
                duration = min(dt, (target-v)/accel)
                next_v = v+accel*duration
            elif v > target+1e-9:
                duration = min(dt, (v-target)/decel)
                next_v = v-decel*duration
            else:
                duration = min(dt, max(0.0, distance-stop)/max(v, 1e-9))
                next_v = v
        if duration < 1e-10:
            break
        moved += min(distance, (v+next_v)*duration/2)
        v = next_v
        dt -= duration
    return moved, v


def advance_stoppable(agent, dt, speed, segment_free=None, context=None):
    """Follow certified smooth bends; stop only at unblendable corners/end."""
    if not agent.path:
        return
    from continuous_motion import advance
    advance(agent, dt, speed, segment_free=segment_free, context=context)


def flight_bounds(router, platform):
    if router is None or not all(hasattr(router, key)
                                 for key in ('x0', 'y0', 'x1', 'y1')):
        return None
    kind = getattr(platform, 'platform_class', None) or platform.kind
    radius = float(envelope(platform)['footprint_radius_m'])
    return (router.x0 + radius, router.y0 + radius,
            router.x1 - radius, router.y1 - radius)


def _boundary_turn_rate(agent, limits, speed, desired_rate, dt, bounds):
    if bounds is None:
        return desired_rate
    def inside(point):
        return (bounds[0] <= point[0] <= bounds[2]
                and bounds[1] <= point[1] <= bounds[3])
    reach = speed * (2 / limits.max_yaw_rate
                     + 2 * limits.max_yaw_rate / limits.max_yaw_accel + dt)
    if min(agent.x-bounds[0], bounds[2]-agent.x,
           agent.y-bounds[1], bounds[3]-agent.y) > reach:
        return desired_rate
    old_rate = float(getattr(agent, 'air_turn_rate', 0.0))
    rate_low = max(-limits.max_yaw_rate, old_rate-limits.max_yaw_accel*dt)
    rate_high = min(limits.max_yaw_rate, old_rate+limits.max_yaw_accel*dt)
    options = sorted({desired_rate, rate_low, rate_high},
                     key=lambda rate: abs(rate-desired_rate))
    def escape_clear(position, yaw, rate, direction):
        turned = 0.0
        elapsed = 0.0
        horizon = math.pi / limits.max_yaw_rate + 2*limits.max_yaw_rate/limits.max_yaw_accel
        sample_dt = min(.1, dt)
        while elapsed < horizon and turned < math.pi:
            rate = approach(rate, direction*limits.max_yaw_rate,
                            limits.max_yaw_accel*sample_dt)
            yaw += rate*sample_dt
            turned += direction*rate*sample_dt
            position = (position[0]+speed*sample_dt*math.cos(yaw),
                        position[1]+speed*sample_dt*math.sin(yaw))
            if not inside(position):
                return False
            elapsed += sample_dt
        return turned >= math.pi
    for rate in options:
        yaw = agent.yaw + rate*dt
        position = (agent.x+speed*dt*math.cos(yaw),
                    agent.y+speed*dt*math.sin(yaw))
        if inside(position) and any(escape_clear(position, yaw, rate, direction)
                                    for direction in (1, -1)):
            return rate
    raise ConstraintViolation('fixed_wing_turn_clearance_unavailable')


def advance_fixed_wing(agent, dt, speed, segment_free=None, bounds=None):
    """Advance a non-stopping fixed-wing without lateral teleportation.

    The controller follows a look-ahead point on the certified polyline and
    applies the profile's forward-speed and yaw-rate limits.  It is used for
    task transit and recovery approach; fixed-wing loiter is handled by
    ``AirLoiter`` because that controller also accounts for the minimum turn
    radius and a safe orbit entry.
    """
    if not agent.path:
        return
    limits = limits_for(agent, speed)
    minimum = max(0.01, float(limits.min_continuous_speed))
    target_speed = max(minimum, min(float(speed), float(limits.max_speed)))
    current = float(getattr(agent, 'air_v', 0.0) or minimum)
    change = (limits.max_accel if target_speed >= current
              else limits.max_decel) * dt
    current = approach(current, target_speed, change)
    agent.air_v = max(minimum, current)

    follow = getattr(agent, 'follow', None)
    if follow is None:
        return
    capture = max(8.0, agent.air_v * dt * 2.0)
    while (follow.index < len(agent.path) - 1
           and math.dist((agent.x, agent.y), agent.path[follow.index]) <= capture):
        follow.index += 1

    if follow.index >= len(agent.path) - 1 and math.dist(
            (agent.x, agent.y), agent.path[-1]) <= max(20.0, agent.air_v * .4):
        follow.done = True

    # Walk the remaining polyline to a bounded look-ahead point.  Looking at
    # the final endpoint directly makes a fixed wing cut across the inside of
    # a certified turn; the look-ahead keeps the aircraft on the outer arc.
    lookahead = max(30.0, agent.air_v * 1.2)
    start = (agent.x, agent.y)
    if follow.index < len(agent.path):
        remaining = lookahead
        point = tuple(agent.path[follow.index])
        segment_start = start
        for index in range(follow.index, len(agent.path)):
            point = tuple(agent.path[index])
            segment = math.dist(segment_start, point)
            if segment >= remaining and segment > 1e-9:
                fraction = remaining / segment
                point = (segment_start[0] + fraction * (point[0] - segment_start[0]),
                         segment_start[1] + fraction * (point[1] - segment_start[1]))
                break
            remaining -= segment
            segment_start = point

    steering = getattr(agent, 'steering_target', None)
    if steering is not None and getattr(agent, 'continuous_patrol', False):
        point = steering
    dx, dy = point[0] - agent.x, point[1] - agent.y
    if math.hypot(dx, dy) > 1e-9:
        error = clamp_angle(math.atan2(dy, dx) - agent.yaw)
        rate = (2.0 * agent.air_v * math.sin(error) / math.hypot(dx, dy)
                if abs(error) < math.pi / 2
                else math.copysign(limits.max_yaw_rate, error))
        rate = max(-limits.max_yaw_rate, min(limits.max_yaw_rate, rate))
        rate = approach(float(getattr(agent, 'air_turn_rate', 0.0)),
                        rate, limits.max_yaw_accel * dt)
        rate = _boundary_turn_rate(agent, limits, agent.air_v, rate, dt,
                                  bounds or getattr(segment_free, 'flight_bounds', None))
        yaw = clamp_angle(agent.yaw + rate * dt)
        distance = agent.air_v * dt
        candidate = (agent.x + distance * math.cos(yaw),
                     agent.y + distance * math.sin(yaw))
        if segment_free is None or segment_free((agent.x, agent.y), candidate):
            agent.x, agent.y = candidate
            agent.yaw = yaw
            agent.air_turn_rate = rate
            agent.odometer += distance
    agent.ground_v = 0.0


def simulate_path(path,platform,heading_rad,speed_mps,segment_free=None):
    """Planning shares the certified-curve controller with task/return motion."""
    from types import SimpleNamespace
    from interop.limited_motion import MotionPlan,MotionSample,simulate_path as limited_path
    limits=limits_for(platform,speed_mps)
    if not limits.can_pivot:
        return limited_path(path,platform,heading_rad,speed_mps)
    if len(path)<2:return MotionPlan(0.0,heading_rad,[])
    kind=(platform if isinstance(platform,str) else
          getattr(platform,'platform_class',None) or getattr(platform,'kind',None))
    agent=SimpleNamespace(x=path[0][0],y=path[0][1],yaw=heading_rad,speed=speed_mps,kind=kind,
        motion_spec=getattr(platform,'motion_spec',{}) or {},
        ground_v=0.0,odometer=0.0,path=path,follow=SimpleNamespace(index=1,done=False))
    length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
    # Only this private planning agent has immutable path and motion inputs.
    # Live controllers continue checking their route and profile on each tick.
    from continuous_motion import advance
    fixed_route = (limits_for(agent, speed_mps), (tuple(map(tuple, path)), None))
    dt=.1;samples=[]
    for _ in range(int((length/max(speed_mps,1e-9)*4+len(path)*60+60)/dt)):
        before=(agent.x,agent.y,agent.yaw)
        advance(agent,dt,speed_mps,segment_free=segment_free,fixed_route=fixed_route)
        samples.append(MotionSample(math.dist(before[:2],(agent.x,agent.y))/dt,
            clamp_angle(agent.yaw-before[2])/dt,dt))
        if agent.follow.done:
            return MotionPlan(len(samples)*dt,agent.yaw,samples,
                              path_length_m=agent.odometer)
    raise ConstraintViolation('path_motion_infeasible')
