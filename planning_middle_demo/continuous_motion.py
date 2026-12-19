"""Certified C2 path blending and distance-based speed planning for robots.

Only static, clearance-checked curves may replace a routed polyline. Failed
blends split at real waypoints and retain a complete stop/pivot there. Planning,
task execution and recovery consume the same prepared path and speed profile.
"""
import bisect
import math
from dataclasses import dataclass, replace
from functools import lru_cache

from interop.platform_profiles import profile_for
from vehicle_kinematics import clamp_angle, limits_for


@lru_cache(maxsize=8)
def _profile(kind):
    try:
        return profile_for(kind)
    except ValueError:
        if kind and str(kind).upper() not in ('', 'UGV', 'TANK', 'PLANE', 'QUAV'):
            raise
        # Match limits_for's existing legacy fallback for an unnamed agent.
        return profile_for('UGV')


def braking_deceleration(agent, limits=None):
    """The active curve's angular limits can require gentler braking."""
    maximum = (limits or limits_for(agent, agent.speed)).max_decel
    legs = getattr(agent, '_curve_path', ())
    index = getattr(agent, '_curve_leg', 0)
    return min(maximum, legs[index].decel) if legs and index < len(legs) else maximum


def segment_checker(router, platform, peers=(), allow_departure=False):
    """Keep the routed static envelope and scoped risk corridor during blending.

    When peers are supplied the same check also enforces their swept-body
    corridor, using the endpoint rule shared with the forward brake: a peer
    settled on its own separated station only requires physical-body
    clearance.  Without that alignment a route the router certified between
    two parked bodies was braked mid-leg by the peer-aware speed governor,
    every stall escape re-joined the same corridor and the vehicle circled
    forever short of its seat (multitask ASL retry).

    ``allow_departure`` is only set while an escape route is being followed:
    the leg that leaves the current pose may shrink the corridor requirement
    to the current real distance, so a stalled body can leave a buffer it is
    already standing inside.  Ordinary certified legs keep the full rule.
    """
    if router is None or not hasattr(router, 'profile_segment_free'):
        if not peers:
            return None
    kind = (getattr(platform, 'platform_class', None) or
            getattr(platform, 'kind', 'UGV'))
    air = kind in ('PLANE', 'QUAV')
    altitude = float(getattr(platform, 'z', getattr(platform, 'altitude_m', 0.0)))
    turn_router = (router.profile_router(platform)
                   if router is not None and not air
                   and getattr(router, '_scenario', None) is not None
                   and router._scenario.meta.get('ground_turn_clearance') else None)

    def static_free(a, b):
        if router is not None and hasattr(router, 'profile_segment_free'):
            if not router.profile_segment_free(a, b, platform, altitude, altitude):
                return False
            if getattr(router, 'risk_weight', 0.0) > 1e-9:
                threats = router.air_threats if air else router.ground_threats
                if router._segment_hits_threat(a, b, threats):
                    return False
        return True

    def free(a, b):
        if not static_free(a, b):
            return False
        if turn_router is not None and not turn_router.segment_free(a, b):
            return False
        if peers:
            from traffic_contract import _peer_segment_free
            return _peer_segment_free(platform, a, b, peers,
                                      allow_departure=allow_departure)
        return True
    from motion_contract import flight_bounds
    free.flight_bounds = flight_bounds(router, platform) if air else None
    free.static_free = static_free
    return free


@dataclass(frozen=True)
class Leg:
    points: tuple
    headings: tuple
    distances: tuple
    caps: tuple
    source_indices: tuple
    accel: float
    decel: float

    @property
    def length(self):
        return self.distances[-1]

    def pose(self, distance):
        if distance >= self.length-1e-9:
            return (*self.points[-1], self.headings[-1], self.source_indices[-1])
        i = max(0, min(len(self.points)-2,
                       bisect.bisect_right(self.distances, distance)-1))
        span = self.distances[i+1]-self.distances[i]
        u = max(0.0, min(1.0, (distance-self.distances[i])/span))
        a, b = self.points[i:i+2]
        yaw = self.headings[i] + u*clamp_angle(self.headings[i+1]-self.headings[i])
        return (a[0]+u*(b[0]-a[0]), a[1]+u*(b[1]-a[1]),
                clamp_angle(yaw), self.source_indices[i+1])

    def speed_cap(self, distance):
        i = max(0, min(len(self.points)-2,
                       bisect.bisect_right(self.distances, distance)-1))
        # Backward braking envelopes, rather than a stop at every sample.
        return min(self.caps[i], math.sqrt(max(0.0,
            self.caps[i+1]**2+2*self.decel*(self.distances[i+1]-distance))))


def _quintic(p0, p1, v0, v1, a0, a1, h):
    values = []
    for j in (0, 1):
        c0, c1, c2 = p0[j], v0[j]*h, a0[j]*h*h/2
        b0 = p1[j]-c0-c1-c2
        b1 = v1[j]*h-c1-2*c2
        b2 = a1[j]*h*h-2*c2
        values.append((c0, c1, c2, 10*b0-4*b1+b2/2,
                       -15*b0+7*b1-b2, 6*b0-3*b1+b2/2))
    return values


def _at(coefficients, t):
    p, v, a = [], [], []
    # Reuse powers across both axes and all three derivatives. Keep the
    # original products and sum()'s compensated accumulation: changing to
    # Horner form can perturb clearance decisions through round-off.
    t2, t3, t4, t5 = t**2, t**3, t**4, t**5
    for c in coefficients:
        p.append(sum((c[0]*1.0,c[1]*t,c[2]*t2,c[3]*t3,c[4]*t4,c[5]*t5)))
        v.append(sum((c[1]*1.0,2*c[2]*t,3*c[3]*t2,4*c[4]*t3,5*c[5]*t4)))
        a.append(sum((2*c[2]*1.0,6*c[3]*t,12*c[4]*t2,20*c[5]*t3)))
    norm = math.hypot(*v)
    curvature = (v[0]*a[1]-v[1]*a[0])/max(norm**3, 1e-15)
    return tuple(p), math.atan2(v[1], v[0]), curvature


def _samples(points, source_indices, initial=None, final=None):
    lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
    directions = [((b[0]-a[0])/h, (b[1]-a[1])/h)
                  for a, b, h in zip(points, points[1:], lengths)]
    tangents, seconds = [directions[0]], [(0.0, 0.0)]
    for i in range(1, len(points)-1):
        left, right = lengths[i-1:i+1]
        u, v = directions[i-1:i+1]
        tangents.append(tuple((u[j]*right+v[j]*left)/(left+right) for j in (0, 1)))
        seconds.append(tuple(2*(v[j]-u[j])/(left+right) for j in (0, 1)))
    tangents.append(directions[-1]); seconds.append((0.0, 0.0))
    if initial is not None:
        yaw, curvature = initial
        tangents[0] = (math.cos(yaw), math.sin(yaw))
        seconds[0] = (-math.sin(yaw)*curvature, math.cos(yaw)*curvature)
    if final is not None:
        yaw, curvature = final
        tangents[-1] = (math.cos(yaw), math.sin(yaw))
        seconds[-1] = (-math.sin(yaw)*curvature, math.cos(yaw)*curvature)
    result = []
    for i, h in enumerate(lengths):
        coeff = _quintic(points[i], points[i+1], tangents[i], tangents[i+1],
                         seconds[i], seconds[i+1], h)
        straight = (all(abs(tangents[k][j]-directions[i][j]) < 1e-9
                        and abs(seconds[k][j]) < 1e-9
                        for k in (i, i+1) for j in (0, 1)))
        count = 1 if straight else max(16, int(math.ceil(h/1.0)))
        for n in range(0 if i == 0 else 1, count+1):
            point, yaw, curvature = _at(coeff, n/count)
            if n == count:
                point = tuple(points[i+1])
            result.append((point, yaw, curvature, source_indices[i+1]))
    return result


def _leg(samples, limits, terminal_stop=True):
    points, headings, curvatures, indices = zip(*samples)
    distances = [0.0]
    for a, b in zip(points, points[1:]):
        distances.append(distances[-1]+math.dist(a, b))
    peak_k = max(abs(k) for k in curvatures)
    # Reserve angular acceleration for both k*a and v²*dk/ds.
    angular_accel = limits.max_yaw_accel
    accel = min(limits.max_accel, angular_accel/(3*peak_k)) if peak_k > 1e-9 else limits.max_accel
    decel = min(limits.max_decel, angular_accel/(3*peak_k)) if peak_k > 1e-9 else limits.max_decel
    profile = limits.profile or _profile(limits.kind)
    planning, rule = profile['planning'], profile['turning_rule']
    reference = planning['min_turn_radius_ref_m']
    exponent = rule['speed_exponent']
    caps = [limits.max_speed for _ in points]
    for i, k in enumerate(curvatures):
        if abs(k) > 1e-9:
            radius = 1/abs(k)
            caps[i] = min(caps[i], math.sqrt(limits.max_lateral_accel/abs(k)),
                          planning['planning_speed_mps']*(radius/reference)**(1/exponent))
        for j in (i-1, i+1):
            if not 0 <= j < len(points):
                continue
            slope = abs(curvatures[j]-k)/max(abs(distances[j]-distances[i]), 1e-9)
            if slope > 1e-9:
                caps[i] = min(caps[i], math.sqrt(.2*angular_accel/slope))
    # A patrol keeps issuing a new short look-ahead path while the mission is
    # still active.  Braking to zero at every such temporary endpoint made a
    # 45 m/s fixed wing average about 2 m/s.  Real route endpoints still stop
    # normally; only the continuously retargeted patrol certificate may carry
    # cruise speed through its artificial look-ahead boundary.
    caps[-1] = 0.0 if terminal_stop else limits.max_speed
    for i in range(len(caps)-2, -1, -1):
        caps[i] = min(caps[i], math.sqrt(caps[i+1]**2+
                     2*decel*(distances[i+1]-distances[i])))
    return Leg(tuple(points), tuple(headings), tuple(distances), tuple(caps),
               tuple(indices), accel, decel)


def prepare(points, indices, platform, segment_free, initial=None):
    """Fit shared derivatives; split rejected blends at original waypoints."""
    limits = limits_for(platform, platform.speed)
    rule = (limits.profile or _profile(limits.kind))['turning_rule']
    floor = float(rule['radius_floor_m'])
    loop = getattr(platform, '_waiting_loop', None)
    closed_wait = loop is not None and math.dist(points[0], points[-1]) < 1e-7
    seam = (loop.entry_yaw, 0.0) if closed_wait else None

    def fit(first, last):
        for i in range(first+1, last):
            a, b, c = points[i-1:i+2]
            left, right = math.dist(a, b), math.dist(b, c)
            dot = ((b[0]-a[0])*(c[0]-b[0])+(b[1]-a[1])*(c[1]-b[1]))/(left*right)
            if dot < -.5:
                # A reversal has no nonzero-speed tangent; preserve a real stop.
                return fit(first, i)+fit(i, last)
        samples = _samples(points[first:last+1], indices[first:last+1],
                           (seam or initial) if first == 0 else None,
                           seam if last == len(points)-1 else None)
        bad = False
        curved = any(abs(sample[2]) > 1e-9 for sample in samples)
        if last-first > 1 or curved:
            bad = False
            if not bad:
                for a, b in zip(samples, samples[1:]):
                    if (floor and max(abs(a[2]), abs(b[2])) > 1/floor+1e-8
                            or segment_free is not None and not segment_free(a[0], b[0])):
                        bad = True
                        break
        if bad:
            if last-first>1 and limits.kind in ('UGV','TANK'):
                from path_smoothing import round_ground_path
                radius=limits.min_turn_radius*1.15
                original=points[first:last+1]
                rounded=round_ground_path(original,radius,floor,segment_free)
                if rounded!=original:
                    source=[indices[first+min(range(len(original)),key=lambda i:math.dist(p,original[i]))]
                            for p in rounded]
                    source[0],source[-1]=indices[first],indices[last]
                    candidate=_samples(rounded,source,initial if first==0 else None)
                    if all((not floor or abs(s[2])<=1/floor+1e-8) for s in candidate) and all(
                            segment_free is None or segment_free(a[0],b[0]) for a,b in zip(candidate,candidate[1:])):
                        return [_leg(candidate,limits,last<len(points)-1 or not bool(getattr(platform,'continuous_patrol',False)))]
            if last-first == 1:
                # An unsafe moving splice must brake/align to the real line.
                return [_leg(
                    _samples(points[first:last+1], indices[first:last+1]),
                    limits, last < len(points)-1 or not bool(getattr(platform, 'continuous_patrol', False)))]
            # Bounded subdivision preserves usable blends in other portions.
            middle = (first+last)//2
            return fit(first, middle)+fit(middle, last)
        return [_leg(
            samples, limits,
            last < len(points)-1 or not bool(getattr(platform, 'continuous_patrol', False)))]

    return tuple(fit(0, len(points)-1))


def _brake(agent, limits, dt):
    """An abruptly shortened route cannot erase existing stopping distance."""
    old_v = agent.ground_v
    next_v = max(0.0, old_v-limits.max_decel*dt)
    old_w = getattr(agent, '_curve_w', 0.0)
    next_w = math.copysign(max(0.0, abs(old_w)-limits.max_yaw_accel*dt), old_w)
    distance = (old_v+next_v)*dt/2
    angle = (old_w+next_w)*dt/2
    chord = distance if abs(angle) < 1e-9 else distance*math.sin(angle/2)/(angle/2)
    agent.x += chord*math.cos(agent.yaw+angle/2)
    agent.y += chord*math.sin(agent.yaw+angle/2)
    agent.yaw = clamp_angle(agent.yaw+angle)
    agent.odometer += distance
    agent.ground_v = next_v
    agent._curve_w = next_w
    agent._curve_signature = None
    if next_v < 1e-8:
        agent.replan_after_stop = True


def _reuse_prefix(agent, points, indices, segment_free):
    """Keep an unaffected certified prefix when only a distant endpoint moves.

    A new quintic at the current pose changes its tangent/curvature even if
    all nearby waypoints are identical. Reusing their actual reference avoids
    that repeated splice. Stop at the last shared waypoint before joining the
    changed tail; never retain a certificate for a different router/context.
    """
    old_path = agent._curve_signature[0]
    leg = agent._curve_path[agent._curve_leg]
    old_index = leg.pose(agent._curve_s)[3]
    remaining = list(old_path[old_index:])
    while remaining and math.dist(remaining[0], points[0]) < 1e-7:
        remaining.pop(0)
    if (len(points) < 3 or len(remaining) != len(points)-1
            or remaining[:-1] != points[1:-1]
            or math.dist(remaining[-1], points[-1]) > 20):
        return False
    shared = {point: i for i, point in enumerate(points[1:-1], 1)}
    cuts = [(i, shared[point]) for i, point in enumerate(leg.points)
            if point in shared and leg.distances[i] > agent._curve_s+1e-7]
    if not cuts:
        return False
    cut, tail_index = cuts[-1]
    if (not bool(getattr(agent, 'continuous_patrol', False))
            and agent.ground_v**2/(2*leg.decel)
            > leg.distances[cut]-agent._curve_s+1e-7):
        return False
    caps = list(leg.caps[:cut+1])
    caps[-1] = 0.0
    for i in range(cut-1, -1, -1):
        caps[i] = min(caps[i], math.sqrt(caps[i+1]**2+
                     2*leg.decel*(leg.distances[i+1]-leg.distances[i])))
    lookup = {point: index for point, index in zip(points, indices)}
    source = tuple(lookup.get(old_path[i], indices[0])
                   for i in leg.source_indices[:cut+1])
    kept = replace(leg, points=leg.points[:cut+1], headings=leg.headings[:cut+1],
                   distances=leg.distances[:cut+1], caps=tuple(caps),
                   source_indices=source)
    tail = prepare(points[tail_index:], indices[tail_index:], agent, segment_free)
    agent._curve_path = (kept,)+tail
    agent._curve_leg = 0
    return True


def _brake_on_curve(agent, dt):
    """Decelerate on the previous certificate before a changed route is joined."""
    from motion_contract import line_step
    leg = agent._curve_path[agent._curve_leg]
    before_yaw = agent.yaw
    step, agent.ground_v = line_step(agent.ground_v, 0, leg.accel, leg.decel,
                                    leg.length-agent._curve_s, dt)
    agent._curve_s = min(leg.length, agent._curve_s+step)
    agent.x, agent.y, agent.yaw, _ = leg.pose(agent._curve_s)
    agent.odometer += step
    agent._curve_w = clamp_angle(agent.yaw-before_yaw)/dt


def advance(agent, dt, wanted, segment_free=None, context=None, *, fixed_route=None):
    """Advance one accepted path tick; callers retain swept-body validation."""
    from motion_contract import line_step
    if fixed_route is None:
        limits = limits_for(agent, agent.speed)
        signature = (tuple(tuple(p) for p in agent.path), context)
    else:
        limits, signature = fixed_route
    continuous_patrol = bool(getattr(agent, 'continuous_patrol', False))
    legs = getattr(agent, '_curve_path', None)
    if legs is None or getattr(agent, '_curve_signature', None) != signature:
        # reset() starts at zero. Consume the route origin BEFORE any braking
        # return, otherwise next second's splice inserts this old pose behind us.
        while (agent.follow.index < len(agent.path)-1 and math.dist(
                (agent.x, agent.y), agent.path[agent.follow.index]) < 1e-7):
            agent.follow.index += 1
        points, indices = [(agent.x, agent.y)], [max(0, agent.follow.index-1)]
        for i in range(agent.follow.index, len(agent.path)):
            point = tuple(agent.path[i])
            if math.dist(points[-1], point) > 1e-7:
                points.append(point); indices.append(i)
        if len(points) < 2:
            agent.follow.done = True; agent.ground_v = 0.0
            return
        previous = getattr(agent, '_curve_signature', None)
        on_reference = (legs and previous is not None and math.dist(
            legs[agent._curve_leg].pose(agent._curve_s)[:2], (agent.x, agent.y)) < 1e-7)
        # Braking on the old certificate changes the splice origin. A leg
        # certified from the requested origin need not be clear from here.
        # Stop on the old reference and ask the caller for a fresh route.
        static_free = getattr(segment_free, 'static_free', None)
        if static_free is not None and not static_free(points[0], points[1]):
            if on_reference and agent.ground_v > 1e-8:
                _brake_on_curve(agent, dt)
            elif agent.ground_v > 1e-8:
                _brake(agent, limits, dt)
            if agent.ground_v <= 1e-8:
                agent.replan_after_stop = True
            return
        if (on_reference and previous[1] == context
                and _reuse_prefix(agent, points, indices, segment_free)):
            agent._curve_signature = signature
            return advance(agent, dt, wanted, segment_free, context, fixed_route=fixed_route)
        initial = None
        old_w = getattr(agent, '_curve_w', 0.0)
        heading = math.atan2(points[1][1]-points[0][1], points[1][0]-points[0][0])
        if ((segment_free is not None or continuous_patrol)
                and agent.ground_v > .05
                and abs(clamp_angle(heading-agent.yaw)) < .35):
            initial = (agent.yaw, old_w/agent.ground_v)
        prepared = prepare(points, indices, agent, segment_free, initial=initial)
        continuous_entry = continuous_patrol and prepared[0].caps[-1] > 0
        heading_changed = (
            abs(clamp_angle(prepared[0].headings[0]-agent.yaw))
            > 1e-7)
        if (on_reference and agent.ground_v > 1e-8
                and (heading_changed
                     or (not continuous_entry
                         and (initial is None
                              or agent.ground_v**2/(2*prepared[0].decel)
                              > prepared[0].length+1e-6)))):
            _brake_on_curve(agent, dt)
            return
        legs = prepared
        agent._curve_path = legs; agent._curve_signature = signature
        agent._curve_leg = 0; agent._curve_s = 0.0
        agent._curve_w = old_w if initial is not None else 0.0
    leg = legs[agent._curve_leg]
    continuous_leg = continuous_patrol and leg.caps[-1] > 0
    if agent._curve_s == 0.0:
        if (not continuous_leg
                and agent.ground_v**2/(2*leg.decel) > leg.length+1e-6):
            _brake(agent, limits, dt)
            return
        error = clamp_angle(leg.headings[0]-agent.yaw)
        if abs(error) > 1e-7:
            if agent.ground_v > 1e-8:
                _brake(agent, limits, dt)
            elif (getattr(agent, 'replan_after_stop', False)
                    and agent.follow.index >= len(agent.path)-1
                    and leg.length <= 0.5):
                # A brake-to-pivot can overshoot the final seat by a few
                # centimetres.  The forced replan then routes back to that
                # seat, and pivoting toward it flips the heading by ~pi on
                # every rebuild, so the vehicle spins in place forever.
                # The seat is inside the arrival tolerance: finish the leg
                # instead of chasing the sub-tolerance gap.
                agent.x, agent.y = leg.points[-1]
                agent.odometer += leg.length
                agent.ground_v = 0.0
                agent._curve_w = 0.0
                agent.follow.index = len(agent.path)-1
                agent.follow.done = True
                agent.replan_after_stop = False
            else:
                step, rate = line_step(abs(agent._curve_w), limits.pivot_yaw_rate,
                    limits.max_yaw_accel, limits.max_yaw_accel, abs(error), dt)
                agent.yaw = clamp_angle(agent.yaw+math.copysign(step, error))
                agent._curve_w = math.copysign(rate, error)
            return
    before_yaw = agent.yaw
    cap = min(max(0.0, wanted), limits.max_speed, leg.speed_cap(agent._curve_s))
    remaining = (float('inf') if continuous_leg
                 else leg.length-agent._curve_s)
    step, agent.ground_v = line_step(
        agent.ground_v, cap, leg.accel, leg.decel, remaining, dt)
    agent._curve_s = min(leg.length, agent._curve_s+step)
    agent.x, agent.y, agent.yaw, index = leg.pose(agent._curve_s)
    agent.follow.index = min(index, len(agent.path)-1)
    agent.odometer += step
    agent._curve_w = clamp_angle(agent.yaw-before_yaw)/dt
    if leg.length-agent._curve_s < 1e-7:
        if agent._curve_leg == len(legs)-1:
            if not continuous_patrol:
                agent.ground_v = 0.0
                agent.follow.done = True
        else:
            agent.ground_v = 0.0
            agent._curve_leg += 1; agent._curve_s = 0.0
