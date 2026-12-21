"""Circle/vertical-body separation for participating local simulation platforms."""
from interop.performance import timed
import heapq
import math
from types import SimpleNamespace

from motion_contract import ConstraintViolation, envelope
from vehicle_kinematics import limits_for

# Ground task-level degradation: long enough to outlast dense parking queues,
# short enough that a truly wedged job reports a cause instead of burning the
# whole mission window.  The air-return loiter keeps its own 30 s budget.
TRAFFIC_WAIT_TIMEOUT_S = 60.0


class TrafficConflict(ConstraintViolation):
    """A proposed swept segment would enter another platform's envelope."""

    def __init__(self, other_pid=None):
        self.other_pid = other_pid
        suffix = " (%s)" % other_pid if other_pid else ""
        super().__init__("platform_traffic_clearance_blocked" + suffix)


def peer_is_parked(other):
    """A ground body settled on its own target, loiter dither included.

    Station keeping moves the motion target inside the arrival tolerance
    every second, so "parked" must be judged against that whole window and
    not a sub-metre snap to the instantaneous loiter point.
    """
    target = getattr(other, "target", None)
    if target is None:
        return False
    if not limits_for(other, other.speed).can_pivot:
        return False
    if abs(getattr(other, "ground_v", 0.0)) > 0.05:
        return False
    window = _occupancy_window(other)
    return math.dist((other.x, other.y), target[:2]) <= window


def _occupancy_window(other):
    """How far a settled body may still dither around its station."""
    return max(0.45, float(getattr(other, "arrive_tol", 0.0) or 0.0))


def peer_corridor_clearance(agent, other, start, end, buffer_m=0.4,
                            allow_departure=False):
    """Required centre distance around a peer for one proposed segment.

    Moving peers keep the routing queue buffer.  A peer settled on its own
    separated station is an endpoint obstacle: only the physical bodies must
    clear, exactly like the forward brake in ``safe_speed``.  When the
    segment starts at the agent's own pose (a stall escape), the requirement
    additionally shrinks to the current real distance so an escape that
    never approaches the body is not rejected from inside the buffer.

    The forward brake in ``safe_speed`` also yields to any peer physically
    inside the forward radius regardless of its parking state.  A corridor
    certified below that radius would be braked to zero every tick, so the
    segment certificate never accepts a leg the speed governor cannot drive.
    """
    own = envelope(agent)
    peer = envelope(other)
    if agent.kind == getattr(other, 'kind', None) == 'QUAV':
        from quad_coordination import pair_spacing, policy
        rules = policy()
        if (rules.get('allow_vertical_layers', False)
                and abs(agent.z-other.z) > max(
                    float(rules.get('vertical_m', 10.0)),
                    (own['height_m']+peer['height_m'])/2
                    +own['vertical_margin_m']+peer['vertical_margin_m'])):
            return None
        minimum = pair_spacing(agent, other)
        required = minimum + max(0.0, float(buffer_m))
        if allow_departure and math.dist(start, (agent.x,agent.y)) < 1e-7:
            required = max(minimum, min(required, math.dist(start,(other.x,other.y))))
        return required
    vertical = (
        (own["height_m"] + peer["height_m"]) / 2.0
        + own["vertical_margin_m"] + peer["vertical_margin_m"]
    )
    if abs(centre((*start, agent.z, agent.yaw), agent)
           - centre((other.x, other.y, other.z, other.yaw),
                    other)) > vertical:
        return None
    body = own["footprint_radius_m"] + peer["footprint_radius_m"]
    required = max(body + max(0.0, float(buffer_m)), body + 0.25)
    if allow_departure and math.dist(start, (agent.x, agent.y)) < 1e-7:
        required = max(body, min(required, math.dist(start, (other.x, other.y))))
    own_target = getattr(agent, "target", None)
    peer_target = getattr(other, "target", None)
    if (own_target is not None and peer_target is not None
            and peer_is_parked(other)
            and math.dist(own_target[:2], peer_target[:2])
            >= body + 0.25):
        # The parker keeps dithering inside its arrival window, so its real
        # occupancy is that whole window, not the instantaneous pose.
        required = body + _occupancy_window(other) + max(0.35, float(buffer_m))
        if allow_departure and math.dist(start, (agent.x, agent.y)) < 1e-7:
            required = min(required,
                           math.dist(start, (other.x, other.y)))
    return required


def snapshot_motion(agent):
    """Capture controller state that one integrated movement tick can mutate."""
    follow = getattr(agent, "follow", None)
    loiter = getattr(agent, "loiter", None)
    follow_state = None
    if follow is not None:
        follow_state = {
            key: getattr(follow, key)
            for key in ("index", "done", "replan", "v", "w")
            if hasattr(follow, key)
        }
    loiter_state = None
    if loiter is not None:
        loiter_state = {
            key: getattr(loiter, key)
            for key in ("center", "speed", "min_speed", "current_speed",
                        "turn_rate", "direction")
            if hasattr(loiter, key)
        }
    return dict(
        task_motion=dict(agent._task_motion) if getattr(agent,'_task_motion',None) else None,
        pose=(agent.x, agent.y, agent.z, agent.yaw),
        air_v=getattr(agent, "air_v", 0.0),
        ground_v=getattr(agent, "ground_v", 0.0),
        odometer=getattr(agent, "odometer", 0.0),
        air_turn_rate=getattr(agent, "air_turn_rate", None),
        replan_after_stop=getattr(agent, "replan_after_stop", None),
        follow=follow_state,
        loiter=loiter_state,
        curve={key: getattr(agent, key) for key in (
            '_curve_path','_curve_signature','_curve_leg','_curve_s','_curve_w')
            if hasattr(agent, key)},
    )


def restore_motion(agent, state):
    """Roll a rejected integrated tick back without dropping its route."""
    agent.x, agent.y, agent.z, agent.yaw = state["pose"]
    agent._task_motion=state.get('task_motion')
    agent.air_v = state["air_v"]
    agent.ground_v = state["ground_v"]
    agent.odometer = state["odometer"]
    if state["air_turn_rate"] is None:
        if hasattr(agent, "air_turn_rate"):
            delattr(agent, "air_turn_rate")
    else:
        agent.air_turn_rate = state["air_turn_rate"]
    if state["replan_after_stop"] is None:
        if hasattr(agent, "replan_after_stop"):
            delattr(agent, "replan_after_stop")
    else:
        agent.replan_after_stop = state["replan_after_stop"]
    for key in ('_curve_path','_curve_signature','_curve_leg','_curve_s','_curve_w'):
        if key in state.get('curve', {}):
            setattr(agent, key, state['curve'][key])
        elif hasattr(agent, key):
            delattr(agent, key)
    follow = getattr(agent, "follow", None)
    if follow is not None and state["follow"] is not None:
        for key, value in state["follow"].items():
            setattr(follow, key, value)
    loiter = getattr(agent, "loiter", None)
    if loiter is not None and state["loiter"] is not None:
        for key, value in state["loiter"].items():
            setattr(loiter, key, value)


def hold_for_traffic(agent):
    """Hold a stoppable platform after a rejected conflict sweep.

    The hold is deliberately represented as zero motion for the next control
    tick.  The caller records and commits that stationary sweep so other
    platforms still see a real, collision-free occupancy interval.
    """
    limits = limits_for(agent, agent.speed)
    if not limits.can_pivot:
        return False
    agent.ground_v = 0.0
    agent.air_v = 0.0
    agent.replan_after_stop = True
    agent._traffic_wait = getattr(agent, "_traffic_wait", 0.0) + 0.1
    return True


def centre(pose,kind):
    name=getattr(kind,'platform_class',None) or getattr(kind,'kind',None) or kind
    return pose[2] if name in ('PLANE', 'QUAV') else float(envelope(kind)['height_m'])/2


def _turning_clearance(a0,a1,kind_a,b0,b1,kind_b):
    ea,eb=envelope(kind_a),envelope(kind_b)
    vertical=(ea['height_m']+eb['height_m'])/2+ea['vertical_margin_m']+eb['vertical_margin_m']
    name_a=getattr(kind_a,'platform_class',None) or getattr(kind_a,'kind',None) or kind_a
    name_b=getattr(kind_b,'platform_class',None) or getattr(kind_b,'kind',None) or kind_b
    air_a,air_b=name_a in ('PLANE','QUAV'),name_b in ('PLANE','QUAV')
    required = ea['footprint_radius_m'] + eb['footprint_radius_m']
    if name_a == name_b == 'QUAV':
        from quad_coordination import pair_spacing, policy, swept_distance
        required = pair_spacing(kind_a, kind_b)
        rules = policy()
        vertical = max(vertical, float(rules.get('vertical_m', 10.0))) if rules.get('allow_vertical_layers', False) else math.inf
        initial = math.dist(a0[:2], b0[:2])
        # A QUAV pair that is already inside the required horizontal spacing
        # cannot be repaired by holding both bodies in place.  Permit only the
        # lower pid to rotate and depart without reducing the current swept
        # separation; the higher pid continues to yield.  This preserves the
        # 12 m policy while giving an already crowded pair one deterministic,
        # non-worsening exit instead of a symmetric traffic_yield deadlock.
        if initial < required:
            first_pid = getattr(kind_a, 'pid', None)
            second_pid = getattr(kind_b, 'pid', None)
            if (first_pid is not None and second_pid is not None
                    and str(first_pid) > str(second_pid)):
                return False
            final = math.dist(a1[:2], b1[:2])
            return final >= initial - 1e-9 and swept_distance(a0, a1, b0, b1) >= initial - 1e-9
    za0,za1=(a0[2],a1[2]) if air_a else (float(ea['height_m'])/2,)*2
    zb0,zb1=(b0[2],b1[2]) if air_b else (float(eb['height_m'])/2,)*2
    z0=za0-zb0
    dz=za1-zb1-z0
    lo,hi=0.0,1.0
    if abs(dz)<1e-10:
        if abs(z0)>vertical:return True
    else:
        first,last=sorted(((-vertical-z0)/dz,(vertical-z0)/dz))
        lo,hi=max(lo,first),min(hi,last)
        if lo>hi:return True
    x,y=a0[0]-b0[0],a0[1]-b0[1]
    vx,vy=a1[0]-a0[0]-b1[0]+b0[0],a1[1]-a0[1]-b1[1]+b0[1]
    norm=vx*vx+vy*vy
    t=max(lo,min(hi,-(x*vx+y*vy)/norm)) if norm>1e-12 else lo
    return math.hypot(x+vx*t,y+vy*t)>=required-1e-7


def right_of_way(agent, other, dx=None, dy=None):
    """True when ``agent`` must give way to ``other``.

    Rules, in order: explicit mission priority, same-direction convoy (the
    body already ahead keeps the road), oncoming traffic (keep right, so the
    vehicle that has the peer on its left yields), crossing traffic (yield to
    the body on the right), then platform id as a deterministic tie-break.
    Each rule is antisymmetric, so exactly one of two otherwise equal bodies
    yields.
    """
    if dx is None or dy is None:
        dx = float(getattr(other, 'x', 0.0)) - float(getattr(agent, 'x', 0.0))
        dy = float(getattr(other, 'y', 0.0)) - float(getattr(agent, 'y', 0.0))
    own_priority = float(getattr(agent, 'traffic_priority', 0.0) or 0.0)
    peer_priority = float(getattr(other, 'traffic_priority', 0.0) or 0.0)
    if abs(own_priority - peer_priority) > 1e-9:
        return own_priority < peer_priority
    own_yaw = float(getattr(agent, 'yaw', 0.0) or 0.0)
    peer_yaw = float(getattr(other, 'yaw', 0.0) or 0.0)
    alignment = math.cos(own_yaw - peer_yaw)
    # Positive side means the peer sits to the agent's left.
    side = math.sin(math.atan2(dy, dx) - own_yaw) if (dx or dy) else 0.0
    if alignment > .8:
        own_target = getattr(agent, 'target', None)
        peer_target = getattr(other, 'target', None)
        if own_target and peer_target:
            ax, ay = own_target[0] - agent.x, own_target[1] - agent.y
            bx, by = peer_target[0] - other.x, peer_target[1] - other.y
            an, bn = math.hypot(ax, ay), math.hypot(bx, by)
            if an > 1 and bn > 1 and (ax*bx + ay*by)/(an*bn) > .8:
                # Common flow: the vehicle already ahead keeps right of way.
                return dx*(ax/an + bx/bn) + dy*(ay/an + by/bn) > .1
        return agent.pid > other.pid
    if alignment < -.6:
        # Head-on: the sign of a per-body "left" flips with the heading, so
        # both vehicles would see the other on their left.  Use one canonical
        # reference (the lower platform id) for the lane side; the body that
        # is offset to that reference's right keeps the road and the other
        # gives way, which is exactly one vehicle for any asymmetry.
        lead, follow = ((agent, other)
                        if str(agent.pid) <= str(other.pid)
                        else (other, agent))
        right = (math.sin(lead.yaw), -math.cos(lead.yaw))
        midx = (lead.x + follow.x) / 2.0
        midy = (lead.y + follow.y) / 2.0
        follow_lat = ((follow.x - midx) * right[0]
                      + (follow.y - midy) * right[1])
        if abs(follow_lat) <= 0.05:
            return str(agent.pid) > str(other.pid)
        if agent is lead:
            return follow_lat > 0.0
        return follow_lat < 0.0
    if abs(side) > 1e-6:
        return side < 0
    return agent.pid > other.pid


def overtake_clearance(own_kind, lead_kind, oncoming_kinds=(),
                       corridor_width_m=None, margin_m=0.5):
    """Whether a lane is wide enough to pass a slower body in place.

    ``None`` (an open field) leaves room by definition.  Without an oncoming
    body a narrow lane can still be borrowed; with one, the pass needs the
    two bodies plus the margin, and the caller must wait instead.
    """
    own = float(envelope(own_kind)['footprint_radius_m'])
    lead = float(envelope(lead_kind)['footprint_radius_m'])
    required = own + lead + max(0.0, float(margin_m))
    if oncoming_kinds:
        required += max(float(envelope(kind)['footprint_radius_m'])
                        for kind in oncoming_kinds)
        required += max(0.0, float(margin_m))
    if corridor_width_m is None:
        return True
    return float(corridor_width_m) >= required


def oncoming_within(agent, others, horizon_s=None):
    """Nearest opposing body that is closing inside the stop horizon."""
    from continuous_motion import braking_deceleration
    own_speed = max(abs(float(getattr(agent, 'ground_v', 0.0))), .5)
    decel = braking_deceleration(agent)
    horizon = float(horizon_s if horizon_s is not None else max(
        4.0, own_speed / max(decel, .01) + 2.0))
    direction = (math.cos(agent.yaw), math.sin(agent.yaw))
    best = None
    for other in others:
        if getattr(other, 'pid', None) == agent.pid:
            continue
        dx = float(getattr(other, 'x', 0.0)) - agent.x
        dy = float(getattr(other, 'y', 0.0)) - agent.y
        along = dx*direction[0] + dy*direction[1]
        if along <= 0:
            continue
        if math.cos(agent.yaw - float(getattr(other, 'yaw', 0.0))) > -.6:
            continue
        other_v = max(abs(float(getattr(other, 'ground_v', 0.0) or 0.0)),
                      abs(float(getattr(other, 'air_v', 0.0) or 0.0)))
        if along / max(own_speed + other_v, 1e-6) > horizon:
            continue
        if best is None or along < best[0]:
            best = (along, other)
    return best[1] if best else None


def diagnose_deadlock(agents, min_wait_s=5.0):
    """Summarise mutually blocked ground bodies, or return None."""
    waits = {}
    for pid, agent in agents.items():
        blocker = getattr(agent, '_traffic_last_blocker', None)
        if (blocker and blocker in agents and blocker != pid
                and getattr(agent, '_traffic_wait', 0.0) >= min_wait_s):
            waits[pid] = blocker
    cycle = None
    for start in sorted(waits):
        path = [start]
        cursor = waits.get(start)
        while cursor is not None and cursor not in path:
            path.append(cursor)
            cursor = waits.get(cursor)
        if cursor == start and len(path) >= 2:
            if cycle is None or len(path) > len(cycle):
                cycle = path
    if cycle is None:
        return None
    return dict(
        kind='traffic_deadlock',
        cycle=list(cycle),
        waits={pid: waits[pid] for pid in cycle},
        blocked_segment=[
            dict(pid=pid,
                 pos=[round(float(agents[pid].x), 2),
                      round(float(agents[pid].y), 2)],
                 target=[round(float(v), 2)
                         for v in (getattr(agents[pid], 'target', None) or ())[:2]])
            for pid in cycle
        ])


def traffic_wait_expired(agent, timeout_s=TRAFFIC_WAIT_TIMEOUT_S):
    """A recovery already failed and the body has waited past the budget."""
    recovery = getattr(agent, '_traffic_recovery', None) or {}
    return (getattr(agent, '_traffic_wait', 0.0) >= float(timeout_s)
            and bool(recovery.get('failed')))


def separated(a0,a1,kind_a,b0,b1,kind_b):
    from body_geometry import separated as boxes_separated
    ea,eb=envelope(kind_a),envelope(kind_b)
    def air(kind):return (getattr(kind,'platform_class',None) or getattr(kind,'kind',None) or str(kind)) in ('PLANE','QUAV')
    name_a=getattr(kind_a,'platform_class',None) or getattr(kind_a,'kind',None) or str(kind_a)
    name_b=getattr(kind_b,'platform_class',None) or getattr(kind_b,'kind',None) or str(kind_b)
    if (name_a == name_b == 'QUAV'
            or not air(kind_a) and not air(kind_b)):
        return _turning_clearance(a0,a1,kind_a,b0,b1,kind_b)
    return (boxes_separated(a0,a1,ea,b0,b1,eb,air(kind_a),air(kind_b))
            and _turning_clearance(a0,a1,kind_a,b0,b1,kind_b))


def _outside_speed_horizon(agent,other,wanted,v,deceleration,radius,dt):
    """A sufficient bound for a peer to leave both speed rules unchanged."""
    radius=max(radius,radius+_occupancy_window(other))
    forward=2*radius+abs(v)*dt+.1+max(0.,wanted)**2/(2*deceleration)
    horizon=max(4.,v/max(deceleration,.01)+radius/max(v,1.))
    other_speed=max(abs(getattr(other,'ground_v',0.)),abs(getattr(other,'air_v',0.)))
    relative=max(abs(v),abs(wanted)*.25)+other_speed
    reach=max(forward,radius+relative*horizon)+1e-7
    dx,dy=other.x-agent.x,other.y-agent.y
    return dx*dx+dy*dy>reach*reach


def safe_speed(agent,others,wanted,dt=.1):
    """Brake for bodies ahead; priority resolves predicted crossing conflicts."""
    priority_protected = set()
    if getattr(agent, 'kind', None) == 'QUAV':
        from quad_coordination import priority_yields, speed_limit
        others = list(others)
        wanted = speed_limit(agent, others, wanted, dt)
        if (getattr(agent, '_quad_yield_escape', False)
                or getattr(agent, '_traffic_escape_active', False)):
            # The escape path itself is certified against the moving envelope
            # by continuous_motion.segment_checker.  Do not let the old
            # right-of-way loop immediately veto that collision-checked path.
            return max(0.0, float(wanted))
    from continuous_motion import braking_deceleration
    own=(agent.x,agent.y,agent.z,agent.yaw)
    limits=limits_for(agent,agent.speed)
    deceleration=braking_deceleration(agent, limits)
    v=getattr(agent,'ground_v',0.0) if limits.can_pivot else getattr(agent,'air_v',0.0)
    direction=(math.cos(agent.yaw),math.sin(agent.yaw))
    allowed=max(0.0,wanted)
    own_target=getattr(agent,'target',None)
    e=envelope(agent)
    own_height=centre(own,agent)
    for other in others:
        if other.pid==agent.pid:continue
        f=envelope(other)
        if abs(own_height-centre((other.x,other.y,other.z,other.yaw),other))>(e['height_m']+f['height_m'])/2+e['vertical_margin_m']+f['vertical_margin_m']:
            continue
        radius=e['footprint_radius_m']+f['footprint_radius_m']+.25
        if _outside_speed_horizon(agent,other,wanted,v,deceleration,radius,dt):
            continue
        if agent.kind == 'QUAV' and other.kind == 'QUAV':
            # The same asymmetric pid order used by QUAV station keeping is
            # authoritative inside the close horizon.  Otherwise the generic
            # oncoming/crossing rules can override that order and make both
            # bodies yield to one another, freezing a patrol until timeout.
            if priority_yields(agent, other):
                allowed = 0.0
                agent._quad_yield_for = other.pid
                agent._traffic_last_blocker = other.pid
                continue
            if priority_yields(other, agent):
                priority_protected.add(other.pid)
        other_v=getattr(other,'ground_v',0.0) if limits_for(other,other.speed).can_pivot else getattr(other,'air_v',0.0)
        peer_target=getattr(other,'target',None)
        peer_parked = peer_is_parked(other)
        # A settled body whose own goal is a different, separated station is
        # an endpoint obstacle, not a crossing-right-of-way holder.  Its real
        # occupancy stays enforced by the swept-envelope guard; the forward
        # brake below still stops the vehicle before the body, using the
        # physical envelope rather than the routing buffer: that buffer is a
        # planner queue margin, not a wall, and treating it as one froze
        # arriving vehicles one braking distance short of seats the router
        # had already certified (the multitask ASL retry looped on stall
        # detours and never arrived).
        peer_endpoint = bool(
            peer_parked and own_target and peer_target
            and math.dist(own_target[:2], peer_target[:2])
            >= e['footprint_radius_m']+f['footprint_radius_m']+0.25
        )
        if peer_endpoint:
            # The parker dithers inside its arrival window; brake for that
            # whole occupancy so a later dither step cannot flip the brake
            # between zero and full speed at the same standstill.
            # Far away the ordinary physical envelope suffices: braking at
            # 30 m for a window-sized margin would shave speed on every
            # open-road pass.  Only the final approach needs the window.
            gap = math.hypot(other.x-agent.x, other.y-agent.y)
            if gap <= (e['footprint_radius_m']+f['footprint_radius_m']
                       + 2.0*_occupancy_window(other) + 4.0):
                radius=(e['footprint_radius_m']+f['footprint_radius_m']
                        +_occupancy_window(other)+.25)
        dx,dy=other.x-agent.x,other.y-agent.y
        along=dx*direction[0]+dy*direction[1]
        lateral=abs(dx*direction[1]-dy*direction[0])
        if along>0 and lateral<radius:
            entry=max(0.0,along-math.sqrt(max(0.0,radius*radius-lateral*lateral))-v*dt-.1)
            allowed=min(allowed,math.sqrt(2*deceleration*entry))
        if peer_endpoint:
            continue
        vx=direction[0]*max(v,wanted*.25)-math.cos(other.yaw)*other_v
        vy=direction[1]*max(v,wanted*.25)-math.sin(other.yaw)*other_v
        norm=vx*vx+vy*vy
        yields=right_of_way(agent,other,dx,dy)
        if (norm>1e-9 and yields and not peer_parked
                and other.pid not in priority_protected):
            t=(dx*vx+dy*vy)/norm
            horizon=max(4.0,v/max(deceleration,.01)+radius/max(v,1.0))
            if 0<t<horizon and math.hypot(dx-vx*t,dy-vy*t)<radius:
                allowed=0.0
                agent._traffic_last_blocker=other.pid
    if allowed > 1e-6 and getattr(agent, '_traffic_last_blocker', None):
        agent._traffic_last_blocker = None
    return allowed


def _recovery_state(agent, others, router):
    def body(subject):
        return (subject.pid, subject.kind, subject.x, subject.y, subject.z,
                subject.yaw, getattr(subject,'ground_v',0.0),
                getattr(subject,'air_v',0.0), getattr(subject,'speed',0.0),
                tuple(getattr(subject,'target',None) or ()))
    follow = getattr(agent,'follow',None)
    return (id(router), body(agent),
            tuple(tuple(point) for point in (agent.path or [])),
            getattr(follow,'index',None),
            tuple(sorted(body(peer) for peer in others if peer.pid != agent.pid)))


def recover_traffic(agent, others, router, at_s, blocker=None):
    """One recovery gate for task, collision and return callers.

    Repeated failed searches with identical inputs are memoized. Changed inputs
    can retry after five simulated seconds; safety checks still run every tick.
    Positive results are installed by the original collision-checked planners.
    """
    peers = list({peer.pid:peer for peer in others if peer.pid != agent.pid}.values())
    parked_signature = tuple(sorted(
        (peer.pid, round(peer.x, 1), round(peer.y, 1))
        for peer in peers if peer_is_parked(peer)))
    signature = (_recovery_state(agent, peers, router), parked_signature)
    previous = getattr(agent,'_traffic_recovery',None)
    if previous is not None:
        if previous['failed'] and previous['signature'] == signature:
            return False
        if at_s-previous['at_s'] < 5.0:
            return False
    success = local_detour(agent, peers, router)
    if not success:
        if blocker is None:
            own = envelope(agent)
            candidates = [peer for peer in peers if agent.pid > peer.pid
                and abs(centre((agent.x,agent.y,agent.z,agent.yaw),agent)
                        -centre((peer.x,peer.y,peer.z,peer.yaw),peer))
                    <= (own['height_m']+envelope(peer)['height_m'])/2
                       +own['vertical_margin_m']+envelope(peer)['vertical_margin_m']
                and math.dist((agent.x,agent.y),(peer.x,peer.y))
                    < own['footprint_radius_m']+envelope(peer)['footprint_radius_m']+10]
            blocker = min(candidates,key=lambda peer:(math.dist(
                (agent.x,agent.y),(peer.x,peer.y)),peer.pid),default=None)
        if blocker is not None:
            success = yield_clearance(agent,blocker,peers,router,try_local=False)
    agent._traffic_recovery = dict(at_s=float(at_s),failed=not success,router=router,
                                  signature=signature)
    return bool(success)


def detour_after_wait(agent, others, router, at_s, wait_s=3.0):
    """Retry sustained standstill with a bounded, five-second cooldown.

    Ordinary following waits are cheap; a stationary circular yield must
    eventually try a spatial escape even before a collision guard fires.
    """
    if getattr(agent, '_traffic_wait', 0.0) < wait_s:
        agent._traffic_wait_recovery_failures = 0
        return False
    target = getattr(agent, 'target', None)
    if target is None or math.dist((agent.x, agent.y), target) < .5:
        agent._traffic_wait_recovery_failures = 0
        return False
    # Collision recovery remains immediate and safety-checked. This path only
    # searches for an opportunistic detour after ordinary following has
    # stalled. A dense parking area can fail that search repeatedly, so back
    # off after consecutive failures while resetting as soon as the platform
    # is moving again or a detour succeeds.
    failures = int(getattr(agent, '_traffic_wait_recovery_failures', 0))
    previous = getattr(agent, '_traffic_recovery', None)
    if failures and previous is not None and previous.get('failed'):
        retry_s = min(30.0, 5.0 * (2 ** min(failures - 1, 3)))
        if at_s - previous.get('at_s', -math.inf) < retry_s:
            return False
    before = previous
    success = recover_traffic(agent, others, router, at_s)
    current = getattr(agent, '_traffic_recovery', None)
    searched = current is not None and current is not before
    if success:
        agent._traffic_wait_recovery_failures = 0
    elif searched and current.get('failed'):
        agent._traffic_wait_recovery_failures = failures + 1
    return success


def stopped_leg_clear(agent, others, router):
    """Whether a transient stop no longer blocks the original next leg.

    A collision hold can outlive the crossing body that caused it.  The
    detour search also has to clear parked bodies near the final goal, so a
    failed detour is not evidence that the original route is still blocked.
    Release the hold only when both the static/swept corridor and the forward
    speed rule can drive the next original leg.
    """
    path = getattr(agent, "path", None) or []
    follow = getattr(agent, "follow", None)
    if not path or follow is None:
        return False
    peers = list({peer.pid: peer for peer in others
                  if peer.pid != agent.pid}.values())
    start = (agent.x, agent.y)
    index = min(max(0, int(getattr(follow, "index", 0))), len(path) - 1)
    while index < len(path) and math.dist(start, path[index]) <= 1e-7:
        index += 1
    if index >= len(path):
        return False
    end = tuple(path[index][:2])
    if not _path_segment_free(agent, start, end, peers, router):
        return False
    return safe_speed(agent, peers, agent.speed, 0.1) > 0.05


@timed('detour')
def local_detour(agent,others,router):
    """Reconnect to a validated path around nearby bodies.

    The radial candidates handle ordinary crossings cheaply.  Dense parking
    areas are different: several bodies can surround the final leg, so every
    straight shortcut to the goal is blocked even when a short curved escape
    exists.  If those candidates fail, run a bounded grid search whose every
    edge is checked against both static map geometry and the current platform
    envelopes.
    """
    if not agent.path or agent.follow is None:
        return False
    target = getattr(agent, "target", None)
    if target is None:
        target = agent.path[-1]
    start = (agent.x, agent.y)
    peers = [other for other in others
             if getattr(other, "pid", None) != agent.pid]
    # A slow crossing peer owns the road only while it actually crosses.
    # Re-routing the whole ingress around its temporary body sent convoys
    # onto long side loops that met the same peer again further down; the
    # forward brake already resolves the crossing, so the spatial escape
    # ignores peers that are still moving and not settled near the goal.
    # Settled bodies keep blocking the certificate: they will not move away.
    goal_point = tuple(target[:2])
    blockers = [
        other for other in peers
        if peer_is_parked(other)
        or abs(getattr(other, "ground_v", 0.0)) <= 0.05
        or math.dist((other.x, other.y), goal_point) <= 30.0
    ]
    index = min(agent.follow.index, len(agent.path)-1)
    remaining = []
    for point in agent.path[index:]:
        point = tuple(point)
        if not remaining or math.dist(remaining[-1], point) > 1e-7:
            remaining.append(point)
    heading = math.atan2(target[1]-agent.y, target[0]-agent.x)

    def clear(a, b):
        return _path_segment_free(agent, a, b, blockers, router)

    def brake_open(point):
        turn_free = getattr(router, 'profile_turn_free', None)
        if (agent.kind in ('UGV', 'TANK') and turn_free is not None
                and not turn_free(point, agent)):
            return False
        # The segment certificate is static; safe_speed additionally brakes
        # along the current heading.  An escape whose second leg points back
        # into a parked endpoint's brake cone stalls at the hop point again.
        # Require the continuation heading to be actually driveable.
        bearing = math.atan2(target[1]-point[1], target[0]-point[0])
        probe = SimpleNamespace(
            pid=agent.pid, kind=agent.kind, speed=agent.speed,
            x=point[0], y=point[1], z=agent.z, yaw=bearing,
            ground_v=0.0, air_v=0.0, target=agent.target)
        return safe_speed(probe, blockers, agent.speed, 0.1) > 0.05

    def install(path):
        if not all(clear(first, second)
                   for first, second in zip(path, path[1:])):
            return False
        simplified = _simplify_path(agent, path, blockers, router)
        # Simplification merges segments with the static certificate only.
        # If the merged leg re-enters a parked endpoint's brake cone the
        # escape stalls again at the same standstill; keep the original
        # driveable waypoints in that case instead of the shorter polyline.
        escape_checked = (
            getattr(agent, '_quad_yield_escape', False)
            or getattr(agent, '_traffic_escape_active', False)
        )
        driveable = escape_checked or all(
            safe_speed(SimpleNamespace(
                pid=agent.pid, kind=agent.kind, speed=agent.speed,
                x=a[0], y=a[1], z=agent.z,
                yaw=math.atan2(b[1]-a[1], b[0]-a[0]),
                ground_v=0.0, air_v=0.0, target=agent.target),
                blockers, agent.speed, 0.1) > 0.05
            for a, b in zip(simplified, simplified[1:])
            if math.dist(a, b) > 1e-7
        )
        if driveable:
            path = simplified
        agent.path = [(float(point[0]), float(point[1])) for point in path]
        agent.follow.index = 1
        agent.follow.done = False
        agent.follow.replan = False
        if hasattr(agent.follow, "v"):
            agent.follow.v = 0.0
        if hasattr(agent.follow, "w"):
            agent.follow.w = 0.0
        agent.replan_after_stop = False
        agent._traffic_escape_active = True
        return True

    for radius in (3.0, 6.0, 10.0, 12.0, 18.0, 24.0):
        for offset in (0.0, -math.pi/4, math.pi/4,
                       -math.pi/2, math.pi/2,
                       -3*math.pi/4, 3*math.pi/4, math.pi):
            candidate = (
                agent.x + radius*math.cos(heading+offset),
                agent.y + radius*math.sin(heading+offset),
            )
            if not clear(start, candidate):
                continue
            for join in range(min(len(remaining), 10)):
                if not clear(candidate, remaining[join]):
                    continue
                suffix = remaining[join:]
                if (all(clear(a, b) for a, b in zip(suffix, suffix[1:]))
                        and brake_open(candidate)):
                    return install([start, candidate] + suffix)

    # A radial hop that immediately re-joins the remaining waypoints can
    # still point straight back through the brake zone of a parked endpoint:
    # the segment certificate passes but the forward brake stops the vehicle
    # at the same standstill, so the escape degenerates into small backward
    # hops forever (multitask ASL retry circled 3 m steps for 400 s).  Prefer
    # a candidate from which the direct connection to the mission goal is
    # itself clear, so the escape actually goes around the parked bodies.
    goal = tuple(target[:2])
    for radius in (6.0, 10.0, 14.0, 18.0, 24.0, 30.0):
        for offset in (-math.pi/2, math.pi/2,
                       -3*math.pi/4, 3*math.pi/4,
                       -math.pi/4, math.pi/4, math.pi):
            candidate = (
                agent.x + radius*math.cos(heading+offset),
                agent.y + radius*math.sin(heading+offset),
            )
            if not clear(start, candidate):
                continue
            if clear(candidate, goal) and brake_open(candidate):
                return install([start, candidate, goal])

    # When the mission goal itself is near, search directly to it: a short
    # bounded grid can loop around a parked endpoint whose brake cone blocks
    # every straight shortcut (multitask ASL final seats sit 10-14 m apart,
    # inside each other's brake cones).  Far goals keep the bounded prefix
    # rejoin so one traffic decision never becomes a map-wide A* run.
    # A large ground body can still be inside the parking approach at 140 m.
    # A 40 m prefix then reconnects ahead of a blocking body without routing
    # around it. Keep the node cap, but include the local turning envelope.
    local_reach=max(90.0,min(160.0,3.0*limits_for(agent,agent.speed).min_turn_radius))
    if math.dist(start, goal) <= local_reach:
        path = _bounded_peer_grid(start, goal, agent, blockers, router)
        if path:
            return install(path)
    join_index = next((i for i, point in enumerate(remaining[:10])
                       if clear(point, point)), None)
    if join_index is None:
        return False
    join = remaining[join_index]
    length = math.dist(start, join)
    if length > 40.0:
        local_target = tuple(start[i]+(join[i]-start[i])*40.0/length
                             for i in (0, 1))
        suffix = remaining[join_index:]
    else:
        local_target = join
        suffix = remaining[join_index+1:]
    path = _bounded_peer_grid(start, local_target, agent, blockers, router)
    return bool(path and install(path+suffix))


def _segment_point_distance(point, start, end):
    dx, dy = end[0]-start[0], end[1]-start[1]
    norm = dx*dx + dy*dy
    if norm <= 1e-12:
        return math.hypot(point[0]-start[0], point[1]-start[1])
    u = max(0.0, min(1.0, (
        (point[0]-start[0])*dx + (point[1]-start[1])*dy) / norm))
    return math.hypot(
        point[0]-(start[0]+u*dx),
        point[1]-(start[1]+u*dy),
    )


def _peer_segment_free(agent, start, end, peers, buffer_m=0.4, allow_departure=True):
    yaw=math.atan2(end[1]-start[1],end[0]-start[0]) if math.dist(start,end)>1e-8 else agent.yaw
    own_radius=float(envelope(agent)['footprint_radius_m'])
    left,right=min(start[0],end[0]),max(start[0],end[0])
    bottom,top=min(start[1],end[1]),max(start[1],end[1])
    for other in peers:
        if getattr(other, 'pid', None) == agent.pid:
            continue
        bound=(own_radius+float(envelope(other)['footprint_radius_m'])
               +_occupancy_window(other)+max(0.35,float(buffer_m)))
        if agent.kind == getattr(other,'kind',None) == 'QUAV':
            from quad_coordination import pair_spacing
            bound=max(bound,pair_spacing(agent,other)+max(0.0,float(buffer_m)))
        if (other.x < left-bound or other.x > right+bound
                or other.y < bottom-bound or other.y > top+bound):
            continue
        required = peer_corridor_clearance(
            agent, other, start, end, buffer_m, allow_departure=allow_departure)
        if required is None:
            continue
        if _segment_point_distance(
                (other.x, other.y), start, end) < required - 1e-8:
            return False
        own_kind=getattr(agent,'platform_class',None) or getattr(agent,'kind',None)
        peer_kind=getattr(other,'platform_class',None) or getattr(other,'kind',None)
        if own_kind in ('PLANE','QUAV') or peer_kind in ('PLANE','QUAV'):
            pose=(other.x,other.y,other.z,other.yaw)
            if not separated(
                    (*start,agent.z,yaw),(*end,agent.z,yaw),agent,
                    pose,pose,other):
                return False
    return True


def _path_segment_free(agent, start, end, peers, router, buffer_m=0.4):
    if router is not None and not router.profile_segment_free(
            start, end, agent, agent.z, agent.z):
        return False
    return _peer_segment_free(agent, start, end, peers, buffer_m)


def _simplify_path(agent, path, peers, router):
    unique = []
    for point in path:
        point = tuple(point)
        if not unique or math.dist(unique[-1], point) > 1e-7:
            unique.append(point)
    path = unique
    if len(path) <= 2:
        return list(path)
    result = [tuple(path[0])]
    cursor = 0
    while cursor < len(path)-1:
        chosen = cursor+1
        for candidate in range(len(path)-1, cursor, -1):
            if _path_segment_free(
                    agent, result[-1], path[candidate], peers, router):
                chosen = candidate
                break
        result.append(tuple(path[chosen]))
        cursor = chosen
    return result


def _peer_query(agent, peers):
    """Conservative spatial filter for a single search with fixed peers."""
    if len(peers) < 6:
        return lambda a, b: peers
    cells = {}
    radius = float(envelope(agent)['footprint_radius_m'])
    margin = 0.0
    for i, peer in enumerate(peers):
        bound = radius + float(envelope(peer)['footprint_radius_m']) + _occupancy_window(peer) + 0.4
        if agent.kind == getattr(peer, 'kind', None) == 'QUAV':
            from quad_coordination import pair_spacing
            bound = max(bound, pair_spacing(agent, peer) + 0.4)
        margin = max(margin, bound)
        key = (math.floor(peer.x / 20), math.floor(peer.y / 20))
        cells.setdefault(key, []).append(i)

    def query(a, b):
        x0, x1 = math.floor((min(a[0], b[0])-margin)/20), math.floor((max(a[0], b[0])+margin)/20)
        y0, y1 = math.floor((min(a[1], b[1])-margin)/20), math.floor((max(a[1], b[1])+margin)/20)
        if (x1-x0+1)*(y1-y0+1) >= len(peers):
            return peers
        ids = []
        for x in range(x0, x1+1):
            for y in range(y0, y1+1):
                ids.extend(cells.get((x, y), ()))
        return [peers[i] for i in sorted(ids)]
    return query


@timed('local_grid')
def _bounded_peer_grid(start, target, agent, peers, router):
    """Find a short route in the moving-body field without changing the goal."""
    if math.dist(start, target) <= 1e-6:
        return [start, target]
    # The goal may sit inside a parked neighbour's queue buffer while the
    # planner certified the seat itself; only static geometry gates the
    # goal point here.  Peer clearance is enforced on the connecting legs.
    if router is not None and not router.profile_segment_free(
            target, target, agent, agent.z, agent.z):
        return None
    span = math.dist(start, target)
    max_radius = max(
        [envelope(other)["footprint_radius_m"] for other in peers]
        or [0.0])
    # The search only resolves local crossings.  Large detours belong to the
    # global router; keeping this box bounded prevents a blocked parking slot
    # from turning one control decision into a map-wide A* run.
    extent = max(14.0, min(70.0, span*0.55 + max_radius*2.0 + 6.0))
    xmin, xmax = min(start[0], target[0])-extent, max(start[0], target[0])+extent
    ymin, ymax = min(start[1], target[1])-extent, max(start[1], target[1])+extent
    for attr, low, high, lower_is_min in (
            ("x0", xmin, xmin, True), ("x1", xmax, xmax, False),
            ("y0", ymin, ymin, True), ("y1", ymax, ymax, False)):
        value = getattr(router, attr, None) if router is not None else None
        if value is None:
            continue
        if attr == "x0":
            xmin = max(xmin, float(value))
        elif attr == "x1":
            xmax = min(xmax, float(value))
        elif attr == "y0":
            ymin = max(ymin, float(value))
        else:
            ymax = min(ymax, float(value))
    if xmax <= xmin or ymax <= ymin:
        return None

    cell = max(1.25, min(2.5, span/12.0 if span > 0 else 2.0))
    ix_min = int(math.floor((xmin-start[0])/cell))
    ix_max = int(math.ceil((xmax-start[0])/cell))
    iy_min = int(math.floor((ymin-start[1])/cell))
    iy_max = int(math.ceil((ymax-start[1])/cell))

    def point(node):
        return (start[0]+node[0]*cell, start[1]+node[1]*cell)

    nearby = _peer_query(agent, peers)
    start_node = (0, 0)
    open_heap = [(math.dist(start, target), 0.0, start_node)]
    best = {start_node: 0.0}
    parent = {}
    used = set()
    moves = (
        (-1, -1), (-1, 0), (-1, 1), (0, -1),
        (0, 1), (1, -1), (1, 0), (1, 1),
    )
    while open_heap:
        if len(used) >= 6000:
            return None
        _priority, cost, node = heapq.heappop(open_heap)
        if node in used:
            continue
        used.add(node)
        current = point(node)
        if _final_leg_free(agent, current, target, nearby(current, target), router):
            nodes = [node]
            while nodes[-1] != start_node:
                nodes.append(parent[nodes[-1]])
            nodes.reverse()
            return [start] + [point(item) for item in nodes[1:]] + [target]
        for dx, dy in moves:
            neighbour = (node[0]+dx, node[1]+dy)
            if not (ix_min <= neighbour[0] <= ix_max
                    and iy_min <= neighbour[1] <= iy_max):
                continue
            if neighbour in used:
                continue
            candidate = point(neighbour)
            next_cost = cost + math.dist(current, candidate)
            if next_cost >= best.get(neighbour, float("inf"))-1e-9:
                continue
            if not _path_segment_free(
                    agent, current, candidate, nearby(current, candidate), router):
                continue
            best[neighbour] = next_cost
            parent[neighbour] = node
            heapq.heappush(open_heap, (
                next_cost+math.dist(candidate, target),
                next_cost, neighbour))
    return None


def _final_leg_free(agent, start, end, peers, router):
    """Clearance for the last leg into the agent's own certified seat.

    Neighbouring stations can sit inside each other's routing queue buffer
    while the planner certified every seat and their pair separation.  The
    final approach therefore uses the same occupancy the forward brake
    uses: physical bodies plus the parker's dither window, not the queue
    buffer.  Intermediate legs keep the full corridor rule.
    """
    if router is not None and not router.profile_segment_free(
            start, end, agent, agent.z, agent.z):
        return False
    own_target = getattr(agent, "target", None)
    own = envelope(agent)
    for other in peers:
        required = peer_corridor_clearance(agent, other, start, end)
        if required is None:
            continue
        peer_target = getattr(other, "target", None)
        if (own_target is not None and peer_target is not None
                and peer_is_parked(other)):
            peer = envelope(other)
            body = own["footprint_radius_m"] + peer["footprint_radius_m"]
            if (math.dist(own_target[:2], peer_target[:2])
                    >= body + 0.25
                    and math.dist(end[:2], own_target[:2]) <= 0.05):
                required = min(required, body + _occupancy_window(other)
                               + 0.4)
        if _segment_point_distance(
                (other.x, other.y), start, end) < required - 1e-8:
            return False
    return True


def yield_clearance(agent, blocker, others, router, try_local=True):
    """Move a waiting platform away from the body that caused the conflict.

    A generic shortest-path detour can still point through the blocker when
    both vehicles approach from opposite sides.  This helper deliberately
    chooses a short lateral/backward escape first, then joins a route to the
    original target from that clear position.
    """
    if blocker is None:
        return local_detour(agent, others, router)
    if try_local and local_detour(agent, others, router):
        return True
    start = (agent.x, agent.y)
    dx, dy = agent.x - blocker.x, agent.y - blocker.y
    if math.hypot(dx, dy) < 1e-6:
        dx, dy = -math.cos(agent.yaw), -math.sin(agent.yaw)
    base = math.atan2(dy, dx)
    neighbours = [
        other for other in others
        if getattr(other, "pid", None) != agent.pid
    ]

    def clear(a, b):
        if not _path_segment_free(agent, a, b, neighbours, router):
            return False
        return all(
            separated((*a, agent.z, agent.yaw),
                      (*b, agent.z, agent.yaw), agent,
                      (other.x, other.y, other.z, other.yaw),
                      (other.x, other.y, other.z, other.yaw), other)
            for other in neighbours
            if getattr(other, "pid", None) != agent.pid
        )

    for distance_m in (3.0, 6.0, 10.0, 15.0):
        for angle_offset in (0.0, -math.pi / 4, math.pi / 4,
                             -math.pi / 2, math.pi / 2):
            angle = base + angle_offset
            escape = (
                agent.x + distance_m * math.cos(angle),
                agent.y + distance_m * math.sin(angle),
            )
            if not clear(start, escape):
                continue
            target = getattr(agent, "target", None)
            if target is None and agent.path:
                target = agent.path[-1]
            if target is None:
                # An aircraft rebuilding its orbit can be caught between
                # routes with no target yet.  Do not turn a recoverable
                # clearance conflict into an IndexError.
                continue
            target = tuple(target)
            try:
                route = (router.route(
                    escape, target, agent.can_climb,
                    altitude_m=agent.altitude, platform=agent).path
                    if router is not None else [escape, target])
            except ValueError:
                continue
            path = [start, escape]
            for point in route[1:]:
                point = tuple(float(value) for value in point[:2])
                if point != path[-1]:
                    path.append(point)
            if not all(clear(first, second)
                       for first, second in zip(path, path[1:])):
                continue
            agent.path = [list(point) for point in path]
            if agent.follow is None:
                agent.follow = SimpleNamespace(
                    index=1, done=False, replan=False, v=0.0, w=0.0)
            else:
                agent.follow.index = 1
                agent.follow.done = False
                agent.follow.replan = False
            agent.replan_after_stop = False
            agent._traffic_escape_active = True
            return True
    return False


class Traffic:
    def __init__(self,fleet):
        self.fleet=fleet
        self.rows={}
        self.sweeps={}
        self._motion_subjects={}

    def reset(self):
        self.rows={}
        self.sweeps={}

    def _motion_subject(self,pid,kind,profile):
        spec=profile.get('motion')
        cached=self._motion_subjects.get(pid)
        if cached is None or cached[0]!=kind or cached[1] is not spec:
            cached=(kind,spec,SimpleNamespace(kind=kind,motion_spec=spec or {}))
            cached[2].traffic_radius=float(envelope(cached[2])['footprint_radius_m'])
            self._motion_subjects[pid]=cached
        # Narrow QUAV separation uses the same deterministic pid right-of-way
        # as the task controller.  Keep the return-side traffic subjects
        # identifiable even though their poses are interpolated from rows.
        cached[2].pid=pid
        return cached[2]

    def _pose_at(self,pid,st,at_s):
        for t,dt,a,b in self.rows.get(pid,()):
            if t-1e-8<=at_s<=t+dt+1e-8:
                u=max(0.0,min(1.0,(at_s-t)/dt))
                return (a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]),
                        a[2]+u*(b[2]-a[2]),a[3]+u*(b[3]-a[3]))
        return (*st['pos'],st['z'],st['yaw'])

    def subjects(self,at_s,exclude=()):
        result=[]
        for pid,st in self.fleet.platforms.items():
            p=st.get('return_profile') or {}
            if (pid in exclude or st.get('dead')
                    or (st.get('disabled') and not st.get('withdrawing'))
                    or not p.get('enforce_profiles')):
                continue
            pose=self._pose_at(pid,st,at_s)
            subject = self._motion_subject(pid, p['kind'], p)
            from interop.profile_configuration import runtime_profile
            runtime_profile(subject)
            result.append(SimpleNamespace(pid=pid,x=pose[0],y=pose[1],z=pose[2],yaw=pose[3],
                kind=p['kind'],speed=p['speed'],ground_v=st.get('_motion_v',0.0),air_v=st.get('_motion_v',0.0),target=st.get('_motion_target'),
                motion_spec=p.get('motion',{}),
                _runtime_profile=getattr(subject, '_runtime_profile', None),
                arrive_tol=st.get('_arrive_tol',0.0)))
        return result

    def check(self,pid,kind,t,dt,a,b,exclude=()):
        own_profile=self.fleet.platforms.get(pid,{}).get('return_profile') or {}
        subject=self._motion_subject(pid,kind,own_profile)
        own_box=(min(a[0],b[0]), min(a[1],b[1]),
                 max(a[0],b[0]), max(a[1],b[1]))
        # Use the same timestamp interpolation without constructing two full
        # fleets of namespaces/dictionaries for every 0.1 s transition.
        for other_id,st in self.fleet.platforms.items():
            profile=st.get('return_profile') or {}
            if (other_id==pid or other_id in exclude or st.get('dead')
                    or (st.get('disabled') and not st.get('withdrawing'))
                    or not profile.get('enforce_profiles')):
                continue
            other_kind=profile['kind']
            other=self._motion_subject(other_id,other_kind,profile)
            sweep=self.sweeps.get(other_id)
            position=st['pos']
            peer_box=(min(position[0],sweep[0]),min(position[1],sweep[1]),
                      max(position[0],sweep[2]),max(position[1],sweep[3])) if sweep else (
                          position[0],position[1],position[0],position[1])
            radius=subject.traffic_radius+other.traffic_radius
            if kind == other_kind == 'QUAV':
                # The broad phase must contain the narrow phase's operating
                # separation, including the no-altitude-exemption policy.
                from quad_coordination import pair_spacing
                radius=max(radius,pair_spacing(subject,other))
            if (own_box[0]>peer_box[2]+radius or peer_box[0]>own_box[2]+radius
                    or own_box[1]>peer_box[3]+radius or peer_box[1]>own_box[3]+radius):
                continue
            start=self._pose_at(other_id,st,t)
            end=(self._pose_at(other_id,st,t+dt)
                 if self.rows.get(other_id) else start)
            if not separated(a,b,subject,start,end,other):
                raise TrafficConflict(other_id)
            if kind in ('UGV', 'TANK'):
                # Crews advance a whole second sequentially. A safe 0.1 s
                # move can still park inside a peer's already committed
                # later sweep, leaving no legal stationary fallback. Reserve
                # this stoppable endpoint through the rest of that second.
                finish=t+dt
                horizon=math.ceil(finish-1e-8)
                for at,duration,first,last in self.rows.get(other_id,[]):
                    lo,hi=max(finish,at),min(horizon,at+duration)
                    if hi<=lo+1e-8:
                        continue
                    u,v=(lo-at)/duration,(hi-at)/duration
                    p=tuple(x+u*(y-x) for x,y in zip(first,last))
                    q=tuple(x+v*(y-x) for x,y in zip(first,last))
                    if not separated(b,b,subject,p,q,other):
                        raise TrafficConflict(other_id)

    def commit(self,pid,t,dt,a,b):
        self.rows.setdefault(pid,[]).append((t,dt,a,b))
        previous=self.sweeps.get(pid)
        box=(min(a[0],b[0]),min(a[1],b[1]),max(a[0],b[0]),max(a[1],b[1]))
        self.sweeps[pid]=(min(previous[0],box[0]),min(previous[1],box[1]),
                          max(previous[2],box[2]),max(previous[3],box[3])) if previous else box
