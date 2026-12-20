"""Profile-constrained local return/hover/landing, sharing the task controller."""
from continuous_motion import segment_checker
import math
from types import SimpleNamespace

from motion import AirLoiter, Pose
from motion_contract import (ConstraintViolation, advance_fixed_wing,
                             advance_stoppable, envelope)
from vehicle_kinematics import limits_for, approach
from traffic_contract import (TrafficConflict, hold_for_traffic, recover_traffic,
                              restore_motion, safe_speed, snapshot_motion,
                              detour_after_wait)


SAFE_RECOVERY_MIN_ALTITUDE_M = 160.0
# Two fixed-wing bodies at cruise already need 14.1 m of vertical clearance
# (4.1 m body height plus two 5 m margins).  A 20 m planning band left less
# than 6 m of real margin, so two recovery layers 20 m apart failed their
# mutual traffic check on the first climb tick.  Keep at least one full
# combined-envelope band between neighbouring hold levels.
SAFE_RECOVERY_SEPARATION_M = 30.0
RETURN_STALL_TIMEOUT_S = 120.0
RETURN_PROGRESS_M = 1.0
# A candidate that merely clears the swept-envelope minimum can still sit
# inside the next curve's certified corridor; the waiting vehicle then brakes
# a few metres short and both sides freeze.  Keep a real planning margin so
# one evacuation actually opens the lane.
RETURN_YIELD_CORRIDOR_MARGIN_M = 4.0


def _pause_return_budget(fleet, pid, st, state, now):
    """Advance a hold without letting an exhausted budget break the run loop."""
    budget = st.get('_mission_budget')
    if budget is None or budget.exhausted:
        return True
    try:
        budget.pause_until(now)
        return True
    except ConstraintViolation as exc:
        failed = dict(state or {})
        failed.update(
            status='failed',
            home=list(failed.get('home') or fleet.home.get(pid, st.get('pos', (0, 0)))),
            reason=str(exc),
            finished=now,
        )
        fleet.return_state[pid] = failed
        st['_motion_v'] = 0.0
        fleet.behavior_events.append(dict(
            kind='return_failed',
            pid=pid,
            recorded_at_sim_s=now,
            reason=str(exc),
            pos=list(st.get('pos') or (0, 0)),
            z=float(st.get('z') or 0.0),
            yaw=float(st.get('yaw') or 0.0),
        ))
        return False


def _check_return_progress(st, state, agent, now):
    position = (agent.x, agent.y, agent.z)
    path = tuple(tuple(point) for point in agent.path)
    index = min(max(0, agent.follow.index), len(path))
    remaining = ([position[:2]] + list(path[index:]))
    distance = sum(math.dist(first, second)
                   for first, second in zip(remaining, remaining[1:]))
    stage = state['stage']
    if stage not in ('approach', 'recovery_approach', 'air_hold', 'passage_yield'):
        distance = abs(agent.z - float(state.get('recovery_altitude') or 0))
        if stage in ('safe_loiter', 'capture'):
            distance += abs(math.dist(position[:2], state['landing_center'])
                            - float(state['landing_radius']))
    watch = st.get('_return_watch')
    if watch is None:
        st['_return_watch'] = dict(position=position, moved_at=now,
            progressed_at=now, distance=distance, path=path, stage=stage)
        return
    moved = math.dist(position, watch['position']) >= RETURN_PROGRESS_M
    if moved:
        watch.update(position=position, moved_at=now)
    if stage != watch['stage']:
        watch.update(stage=stage, path=path, distance=distance,
                     progressed_at=now)
    elif path != watch['path']:
        watch.update(path=path, distance=distance)
    elif watch['distance'] - distance >= RETURN_PROGRESS_M:
        watch.update(distance=distance, progressed_at=now)
    if (now - watch['moved_at'] >= RETURN_STALL_TIMEOUT_S
            or now - watch['progressed_at'] >= RETURN_STALL_TIMEOUT_S):
        raise ConstraintViolation('return_no_progress_timeout')


def traffic_speed(fleet,agent,router,target,t):
    traffic=getattr(fleet,'traffic',None)
    peers=traffic.subjects(t,exclude=(agent.pid,)) if traffic else []
    desired=safe_speed(agent,peers,agent.speed)
    agent._traffic_wait=(getattr(agent,'_traffic_wait',0.0)+.1) if desired<.05 and agent.ground_v<.05 else 0.0
    if detour_after_wait(agent, peers, router, t):
        fleet.behavior_events.append(dict(kind='traffic_route_adjusted',
            pid=agent.pid,recorded_at_sim_s=t,path=agent.path,
            mode='traffic_stall_detour'))
        desired=safe_speed(agent,peers,agent.speed)
    elif agent._traffic_wait >= 3.0:
        if not _request_return_yield(fleet, agent, peers, router, t):
            if _start_return_escape(fleet, agent, peers, router, t):
                desired=agent.speed
    return desired


def _start_return_escape(fleet, agent, peers, router, now):
    """Start a certified local retreat after repeated recovery failures.

    A returning body can fall back from a formation inside a peer's routing
    buffer.  The ordinary rejoin planner then has to certify both the
    departure and the complete continuation, and can keep rejecting the pair
    even after the blocking body has moved away.  This retreat certifies only
    the short departure.  On completion the normal return planner resumes
    from the new pose, so the platform still reaches its actual home.
    """
    from traffic_contract import _path_segment_free
    if (agent.kind not in ('UGV', 'TANK') or router is None
            or not getattr(agent, 'path', None)
            or getattr(agent, 'follow', None) is None):
        return False
    previous = getattr(agent, '_return_escape_attempt', -1e9)
    if now - previous < 3.0:
        return False
    agent._return_escape_attempt = now

    start = (float(agent.x), float(agent.y))
    target = getattr(agent, 'target', None)
    headings = []
    if target is not None and math.dist(start, target[:2]) > 1e-6:
        headings.append(math.atan2(target[1]-start[1], target[0]-start[0]))

    # Retreat away from the closest blockers first.  Also probe around the
    # original return heading so a platform is not trapped in a narrow queue
    # where the nearest body is already behind it.
    close = sorted(peers, key=lambda peer: math.dist(
        start, (float(peer.x), float(peer.y))))[:3]
    for peer in close:
        dx, dy = start[0]-float(peer.x), start[1]-float(peer.y)
        if math.hypot(dx, dy) > 1e-6:
            headings.append(math.atan2(dy, dx))
    if not headings:
        headings.append(agent.yaw)
    headings.extend(heading + offset for heading in list(headings)
                    for offset in (-math.pi/2, math.pi/2, math.pi))

    seen = set()
    ordered_headings = []
    for heading in headings:
        marker = int(round(math.atan2(math.sin(heading),
                                      math.cos(heading))*1e5))
        if marker not in seen:
            seen.add(marker)
            ordered_headings.append(heading)

    for radius in (8.0, 12.0, 18.0, 24.0, 32.0):
        for heading in ordered_headings:
            escape = (
                start[0] + radius*math.cos(heading),
                start[1] + radius*math.sin(heading),
            )
            candidates = []
            try:
                routed = router.route(
                    start, escape, False, platform=agent).path
            except ValueError:
                routed = None
            if routed:
                candidates.append(routed)
            candidates.append([start, escape])
            for candidate in candidates:
                path = []
                for point in candidate:
                    point = (float(point[0]), float(point[1]))
                    if not path or math.dist(path[-1], point) > 1e-7:
                        path.append(point)
                if len(path) < 2 or math.dist(path[-1], start) < 1.0:
                    continue
                if not all(_path_segment_free(
                        agent, first, second, peers, router)
                        for first, second in zip(path, path[1:])):
                    continue
                agent.path = [list(point) for point in path]
                agent.follow.index = 1
                agent.follow.done = False
                if hasattr(agent.follow, 'replan'):
                    agent.follow.replan = False
                agent.replan_after_stop = False
                agent._traffic_escape_active = True
                agent._return_escape_active = True
                agent._traffic_recovery = None
                agent._traffic_wait = 0.0
                fleet.behavior_events.append(dict(
                    kind='return_escape_started', pid=agent.pid,
                    recorded_at_sim_s=now, target=list(escape),
                    path=agent.path,
                ))
                return True
    return False


def _resume_return_after_escape(agent, router):
    """Replace a completed escape leg with a fresh route to the real home."""
    if not getattr(agent, '_return_escape_active', False):
        return False
    target = getattr(agent, 'target', None)
    if target is None or router is None:
        return False
    try:
        path = router.route(
            (agent.x, agent.y), target, False, platform=agent).path
    except ValueError:
        return False
    agent.path = [list(point) for point in path]
    agent.follow.index = 1
    agent.follow.done = False
    if hasattr(agent.follow, 'replan'):
        agent.follow.replan = False
    agent.replan_after_stop = False
    agent._traffic_escape_active = False
    agent._return_escape_active = False
    agent._traffic_recovery = None
    return True


def _request_return_yield(fleet, agent, peers, router, now):
    from traffic_contract import (peer_is_parked, _path_segment_free,
                                  _bounded_peer_grid, _segment_point_distance)
    from behavior_runtime import AgentState
    if agent.kind not in ('UGV', 'TANK') or router is None:
        return False
    previous = getattr(agent, '_return_yield_attempt', -1e9)
    cooldown = getattr(agent, '_return_yield_cooldown', 5.0)
    if now - previous < cooldown:
        return False
    agent._return_yield_attempt = now
    def may_be_evacuated(peer):
        state = fleet.return_state.get(peer.pid, {}) or {}
        # Priority covers parked returners too.  A higher pid may otherwise
        # command a lower returned body back onto the road, and that newly
        # returning lower body can then ask the higher one to yield in turn.
        if peer.pid < agent.pid:
            return False
        if state.get('status') == 'returned':
            return True
        # A return pair must have one stable owner from the first request,
        # before either body has reached its yield bay.  The previous check
        # only rejected the reverse request after the lower pid was already
        # in yield_hold/approach; an escape leg could therefore make both
        # bodies yield to each other and leave both parked on the road forever.
        if state.get('status') == 'returning':
            if state.get('yield_for') == agent.pid:
                return False
        # Two returning ground bodies can stop nose-to-nose and neither is
        # "returned", so the settled-body rule alone leaves both waiting for
        # the 120 s progress timeout.  Let the lower pid claim right of way
        # and ask the other to hold in a bay; the higher pid never issues the
        # reverse request, so the pair cannot yield to each other forever.
        return (state.get('status') == 'returning'
                and state.get('stage') in ('yield_hold','approach')
                and peer.pid > agent.pid
                and abs(getattr(peer,'ground_v',0.0)) <= .05)

    candidates = sorted((peer for peer in peers if (
        peer_is_parked(peer) or (fleet.return_state.get(peer.pid,{}).get('stage') == 'approach'
                               and abs(getattr(peer,'ground_v',0.0)) <= .05))
        and may_be_evacuated(peer)
        and math.dist((agent.x, agent.y), (peer.x, peer.y)) < 40),
        key=lambda peer: math.dist((agent.x, agent.y), (peer.x, peer.y)))
    # Only a body that actually sits on the remaining route can be the
    # standstill cause.  Parking clusters put a dozen returned peers within
    # 40 m, and probing an evacuation route for each of them turned one
    # approach into hundreds of full-map searches per retry.
    follow = getattr(agent, 'follow', None)
    path = [tuple(point[:2]) for point in (getattr(agent, 'path', None) or [])]
    index = min(max(1, int(getattr(follow, 'index', 1))), len(path)) if path else 0
    remaining = [(float(agent.x), float(agent.y))] + path[index:]
    own_radius = float(envelope(agent)['footprint_radius_m'])
    corridor_margin = RETURN_YIELD_CORRIDOR_MARGIN_M
    blockers = []
    for blocker in candidates:
        required = (own_radius
                    + float(envelope(blocker)['footprint_radius_m']) + 1.0)
        if any(_segment_point_distance((blocker.x, blocker.y), first, second)
               < required + corridor_margin
               for first, second in zip(remaining, remaining[1:])):
            blockers.append(blocker)
    if not blockers:
        agent._return_yield_cooldown = min(30.0, cooldown * 1.5)
        return False
    for blocker in blockers[:2]:
        provider = fleet.platforms[blocker.pid]
        profile = provider['return_profile']
        mover = AgentState(pid=blocker.pid, x=blocker.x, y=blocker.y,
            z=blocker.z, yaw=blocker.yaw, kind=blocker.kind,
            speed=profile['speed'], can_climb=False,motion_spec=profile.get('motion',{}))
        neighbors = [peer for peer in peers if peer.pid != blocker.pid] + [agent]
        required = (own_radius
                    + float(envelope(blocker)['footprint_radius_m']) + 1.0)
        for radius in (12, 20, 30, 40):
            def corridor_distance(angle_index):
                angle = angle_index*math.pi/8
                point = (blocker.x+radius*math.cos(angle),
                         blocker.y+radius*math.sin(angle))
                if len(remaining) < 2:
                    return 0.0
                return min(_segment_point_distance(point, first, second)
                           for first, second in zip(remaining, remaining[1:]))

            # Push the body toward the side that opens the most corridor
            # first.  Moving it straight away from the waiting vehicle often
            # means further along that same lane, where it blocks again.
            angle_order = sorted((item for item in range(16)),
                                 key=corridor_distance, reverse=True)
            for angle_index in angle_order:
                angle = angle_index*math.pi/8
                target = (blocker.x+radius*math.cos(angle),
                          blocker.y+radius*math.sin(angle))
                if math.dist(target, agent.target) < required:
                    continue
                mover.target = target
                try:
                    path = router.route((mover.x,mover.y), target,
                        False, platform=mover).path
                except ValueError:
                    continue
                if not all(_path_segment_free(mover, first, second, neighbors, router)
                           for first, second in zip(path, path[1:])):
                    continue
                proposed = [peer for peer in peers if peer.pid != blocker.pid]
                proposed.append(SimpleNamespace(**dict(vars(blocker),
                    x=target[0], y=target[1], target=target)))
                corridor_clear = (
                    len(remaining) > 1
                    and all(_path_segment_free(agent, first, second,
                                               proposed, router)
                            for first, second in zip(remaining,
                                                     remaining[1:])))
                corridor_clear = corridor_clear and all(
                    _segment_point_distance(target, first, second)
                    >= required + corridor_margin
                    for first, second in zip(remaining, remaining[1:]))
                if (not corridor_clear
                        and not _bounded_peer_grid(
                            (agent.x, agent.y), tuple(agent.target),
                            agent, proposed, router)):
                    continue
                provider.pop('_return_agent', None)
                provider.pop('_return_watch', None)
                if not _pause_return_budget(
                        fleet, blocker.pid, provider,
                        fleet.return_state.get(blocker.pid), now):
                    continue
                passage_next = next((point for point in remaining[1:]
                                     if math.dist(point, remaining[0]) > 1e-6),
                                    tuple(agent.target))
                passage_length = math.dist(remaining[0], passage_next)
                if passage_length <= 1e-9:
                    continue
                passage_direction = ((passage_next[0]-remaining[0][0])/passage_length,
                                     (passage_next[1]-remaining[0][1])/passage_length)
                fleet.return_state[blocker.pid] = dict(status='returning',
                    home=list(fleet.home[blocker.pid]), yield_for=agent.pid,
                    yield_target=list(target), yield_path=path, stage='yield_approach',
                    passage_start=list(remaining[0]), passage_direction=passage_direction,
                    passage_clearance=required)
                passage_request = fleet.return_state.get(agent.pid, {}).get('status') not in (
                    'returning', 'returned', 'recovered', 'failed', 'lost')
                yield_event = dict(
                    kind='return_yield_started',
                    pid=blocker.pid, for_pid=agent.pid, target=list(target),
                    recorded_at_sim_s=now)
                fleet.behavior_events.append(yield_event)
                if passage_request:
                    fleet.behavior_events.append(dict(
                        yield_event, kind='return_passage_yield_started'))
                agent._return_yield_cooldown = 5.0
                return True
    agent._return_yield_cooldown = min(30.0, cooldown * 1.5)
    return False


def _yield_return_passage(fleet, agent, state, peers, router, now):
    """Retreat to a checked bay when a complete route cannot pass outbound work.

    Preserve home in the return state while following a temporary target.
    Reaching that target is a traffic hold, never evidence of arriving home.
    """
    from traffic_contract import (_bounded_peer_grid, _path_segment_free,
                                  _simplify_path, _segment_point_distance)
    passage = state.get('passage_yield')
    if passage:
        if not agent.follow.done:
            return True
        peer = next((p for p in peers if p.pid == passage['pid']), None)
        direction = passage['direction']
        passed = (peer is None or
                  (peer.x-agent.x)*direction[0] + (peer.y-agent.y)*direction[1]
                  > passage['clearance'])
        if not passed:
            return True
        path = router.route((agent.x, agent.y), passage['home'],
                            False, platform=agent).path
        agent.target = tuple(passage['home'])
        agent.path = [list(point) for point in path]
        agent.follow = SimpleNamespace(index=1, done=False)
        agent.replan_after_stop = False
        agent._traffic_wait = 0.0
        agent._traffic_escape_active = False
        agent._traffic_recovery = None
        state.pop('passage_yield')
        state['stage'] = 'approach'
        fleet.behavior_events.append(dict(kind='return_passage_yield_finished',
            pid=agent.pid, for_pid=passage['pid'], recorded_at_sim_s=now))
        return False
    if (router is None or agent.kind not in ('UGV', 'TANK')
            or state.get('stage') != 'approach'
            or getattr(agent, '_traffic_wait', 0.0) < 3.0):
        return False
    blockers = [peer for peer in peers
                if peer.kind in ('UGV', 'TANK')
                and fleet.platforms.get(peer.pid, {}).get('active')
                and peer.target is not None
                and math.dist((agent.x, agent.y), (peer.x, peer.y)) < 35
                and abs(getattr(peer, 'ground_v', 0.0)) < .05]
    signature = (id(router), tuple(agent.target),
                 tuple((p.pid, p.kind, round(p.x, 1), round(p.y, 1),
                        round(p.z, 1), tuple(p.target or ()),
                        bool(fleet.platforms.get(p.pid, {}).get('active')))
                       for p in sorted(peers, key=lambda p: p.pid)))
    previous = getattr(agent, '_passage_attempt', None)
    if previous and (previous[1] == signature or now-previous[0] < 5.0):
        return False
    agent._passage_attempt = (now, signature)
    start = (agent.x, agent.y)
    for peer in sorted(blockers, key=lambda p: math.dist(start, (p.x, p.y))):
        length = math.dist((peer.x, peer.y), peer.target)
        if length < 1:
            continue
        direction = ((peer.target[0]-peer.x)/length,
                     (peer.target[1]-peer.y)/length)
        # Only an opposing/blocked passage needs this temporary retreat.
        if ((agent.target[0]-agent.x)*direction[0]
                + (agent.target[1]-agent.y)*direction[1] >= 0):
            continue
        clearance = (envelope(agent.kind)['footprint_radius_m']
                     + envelope(peer.kind)['footprint_radius_m'] + 2.0)
        try:
            peer_path = router.route((peer.x, peer.y), peer.target,
                                     False, platform=peer).path
        except ValueError:
            continue
        base = math.atan2(direction[1], direction[0])
        for radius in (8.0, 16.0, 24.0, 40.0):
            for offset in (math.pi/2, -math.pi/2, math.pi/4, -math.pi/4,
                           3*math.pi/4, -3*math.pi/4):
                target = (agent.x+radius*math.cos(base+offset),
                          agent.y+radius*math.sin(base+offset))
                if not router.profile_segment_free(target, target, agent,
                                                    agent.z, agent.z):
                    continue
                # A parked yielding body must leave the outbound route free.
                if any(_segment_point_distance(target, a, b) < clearance
                       for a, b in zip(peer_path, peer_path[1:])):
                    continue
                if _path_segment_free(agent, start, target, peers, router):
                    path = [start, target]
                else:
                    path = _bounded_peer_grid(start, target, agent, peers, router)
                if not path:
                    continue
                path = _simplify_path(agent, path, peers, router)
                agent.path = [list(point) for point in path]
                agent.follow = SimpleNamespace(index=1, done=False)
                agent.replan_after_stop = False
                agent._traffic_escape_active = True
                agent._traffic_wait = 0.0
                state['stage'] = 'passage_yield'
                state['passage_yield'] = dict(pid=peer.pid, direction=direction,
                    clearance=clearance, home=list(agent.target), target=list(target))
                agent.target = target
                fleet.behavior_events.append(dict(kind='return_passage_yield_started',
                    pid=agent.pid, for_pid=peer.pid, target=list(target),
                    path=agent.path, recorded_at_sim_s=now))
                return True
    return False


def _landing_circle_points(center, radius):
    samples = max(24, int(math.ceil(2.0 * math.pi * radius / 12.0)))
    return [
        (
            float(center[0]) + float(radius) * math.cos(
                2.0 * math.pi * index / samples
            ),
            float(center[1]) + float(radius) * math.sin(
                2.0 * math.pi * index / samples
            ),
        )
        for index in range(samples)
    ]


def _landing_circle_clear(router, agent, center, radius):
    """Check the full touchdown-height circuit, not only its centre point."""
    if router is None or not hasattr(router, 'profile_segment_free'):
        return True
    points = _landing_circle_points(center, radius)
    return all(
        router.profile_segment_free(
            start, end, agent, 0.0, 0.0
        )
        for start, end in zip(points, points[1:] + points[:1])
    )


def _airspace_circle_clear(router, agent, center, radius, altitude):
    """Check an airborne hold circuit at its assigned altitude."""
    if router is None or not hasattr(router, 'profile_segment_free'):
        return True
    points = _landing_circle_points(center, radius)
    return all(
        router.profile_segment_free(
            start, end, agent, altitude, altitude
        )
        for start, end in zip(points, points[1:] + points[:1])
    )


def _transition_guard(router, agent, altitude=None):
    """Keep fixed-wing loiter entry and descent inside the certified envelope."""
    if router is None or not hasattr(router, 'profile_segment_free'):
        return None

    def safe(start, end):
        z = float(agent.z if altitude is None else altitude)
        return router.profile_segment_free(start, end, agent, z, z)

    return safe


def _landing_candidates(home):
    home = (float(home[0]), float(home[1]))
    candidates = [home]
    spacing = 30.0
    reach = 480.0
    offsets = [
        (dx, dy)
        for dx in (
            index * spacing
            for index in range(
                -int(reach / spacing), int(reach / spacing) + 1
            )
        )
        for dy in (
            index * spacing
            for index in range(
                -int(reach / spacing), int(reach / spacing) + 1
            )
        )
        if dx or dy
    ]
    offsets.sort(key=lambda item: (
        item[0] * item[0] + item[1] * item[1],
        item[0],
        item[1],
    ))
    candidates.extend(
        (home[0] + dx, home[1] + dy) for dx, dy in offsets
    )
    return candidates


def _allocate_recovery_altitude(fleet, pid, current_z, flight_limits=None):
    """Reserve a vertically separated hold level from the current flight band."""
    current_z = float(current_z)
    if current_z < SAFE_RECOVERY_MIN_ALTITUDE_M:
        raise ConstraintViolation('safe_loiter_altitude_unavailable')
    allocations = getattr(fleet, '_safe_recovery_altitudes', None)
    if allocations is None:
        allocations = {}
        fleet._safe_recovery_altitudes = allocations
    if pid in allocations:
        return float(allocations[pid])
    if flight_limits is not None:
        lower=float(flight_limits.min_altitude_agl or SAFE_RECOVERY_MIN_ALTITUDE_M)
        upper=float(flight_limits.max_altitude_agl or 5000.0)
        for offset in range(int((upper-lower)/SAFE_RECOVERY_SEPARATION_M)+2):
            for candidate in (current_z+offset*SAFE_RECOVERY_SEPARATION_M,
                              current_z-offset*SAFE_RECOVERY_SEPARATION_M):
                if (lower<=candidate<=upper and all(abs(candidate-z)>=SAFE_RECOVERY_SEPARATION_M
                                                   for z in allocations.values())):
                    allocations[pid]=candidate
                    return candidate
        raise ConstraintViolation('safe_loiter_altitude_layers_exhausted')
    upper = min(current_z, 500.0)
    candidate = upper
    while candidate >= SAFE_RECOVERY_MIN_ALTITUDE_M:
        if all(
            abs(candidate - other_altitude)
            >= SAFE_RECOVERY_SEPARATION_M
            for other_altitude in allocations.values()
        ):
            allocations[pid] = float(candidate)
            return float(candidate)
        candidate -= 5.0
    raise ConstraintViolation('safe_loiter_altitude_layers_exhausted')


def _select_recovery_center(
        fleet, pid, router, agent, preferred_center, radius, altitude):
    """Find a complete high-altitude hold circle around the recovery base."""
    cache = getattr(fleet, '_safe_recovery_circle_cache', None)
    if cache is None:
        cache = {}
        fleet._safe_recovery_circle_cache = cache
    candidates = [tuple(preferred_center)]
    candidates.extend(
        center for center in _landing_candidates(preferred_center)
        if tuple(center) != tuple(preferred_center)
    )
    for center in candidates:
        key = (
            round(center[0], 3),
            round(center[1], 3),
            round(radius, 3),
            round(altitude, 3),
        )
        clear = cache.get(key)
        if clear is None:
            clear = _airspace_circle_clear(
                router, agent, center, radius, altitude
            )
            cache[key] = clear
        if clear:
            return [float(center[0]), float(center[1])]
    raise ConstraintViolation('safe_loiter_space_unavailable')


def _select_tangent_recovery_center(
        fleet, pid, router, agent, preferred_center, radius, altitude):
    """Pick a clear orbit whose tangent matches the current aircraft heading.

    A fixed-wing cannot enter an arbitrary circle from a short approach.  When
    the remaining distance is comparable to the turn radius, the two circles
    through the current pose are the only entry orbits that require no lateral
    snap.  Prefer the one whose centre is closest to the recovery home.
    """
    heading = float(agent.yaw)
    offset = (
        -math.sin(heading) * float(radius),
        math.cos(heading) * float(radius),
    )
    candidates = [
        (float(agent.x) + offset[0], float(agent.y) + offset[1]),
        (float(agent.x) - offset[0], float(agent.y) - offset[1]),
    ]
    candidates.sort(key=lambda center: (
        math.dist(center, preferred_center),
        center[0],
        center[1],
    ))
    cache = getattr(fleet, '_safe_recovery_circle_cache', None)
    if cache is None:
        cache = {}
        fleet._safe_recovery_circle_cache = cache
    for center in candidates:
        key = (
            round(center[0], 3),
            round(center[1], 3),
            round(radius, 3),
            round(altitude, 3),
        )
        clear = cache.get(key)
        if clear is None:
            clear = _airspace_circle_clear(
                router, agent, center, radius, altitude
            )
            cache[key] = clear
        if clear:
            return [float(center[0]), float(center[1])]
    return None


def _select_landing_center(fleet, pid, router, agent, home, radius):
    """Allocate a clear, separated fixed-wing landing circuit near home.

    A fixed-wing home was checked as a point footprint at takeoff.  The same
    point is not necessarily clear for the much larger touchdown circle, and
    four simultaneous 60+ m circuits can overlap each other or the low-altitude
    quadrotor return paths.  Select the nearest fully clear circuit and keep
    allocated circuits apart.  Descent itself is serialised separately.
    """
    allocations = getattr(fleet, '_landing_circle_allocations', None)
    if allocations is None:
        allocations = {}
        fleet._landing_circle_allocations = allocations
    if pid in allocations:
        return dict(allocations[pid])
    clear_cache = getattr(fleet, '_landing_circle_clear_cache', None)
    if clear_cache is None:
        clear_cache = {}
        fleet._landing_circle_clear_cache = clear_cache
    used = [
        dict(item) for other, item in allocations.items() if other != pid
    ]
    footprint = float(envelope(agent)['footprint_radius_m'])
    preferred_separation = 2.0 * float(radius) + 2.0 * footprint
    clear_candidates = []
    for center in _landing_candidates(home):
        key = (round(center[0], 3), round(center[1], 3), round(radius, 3))
        clear = clear_cache.get(key)
        if clear is None:
            clear = _landing_circle_clear(router, agent, center, radius)
            clear_cache[key] = clear
        if not clear:
            continue
        separation = min(
            (
                math.dist(center, item['center'])
                for item in used
            ),
            default=math.inf,
        )
        clear_candidates.append((center, separation))
        if separation >= preferred_separation:
            chosen = dict(
                center=[float(center[0]), float(center[1])],
                radius=float(radius),
                separation_m=(
                    None if math.isinf(separation) else round(separation, 3)
                ),
                preferred_separation_m=round(preferred_separation, 3),
                relaxed=False,
            )
            allocations[pid] = chosen
            return dict(chosen)
    if not clear_candidates:
        # Keep the original home as a deterministic fallback.  The normal
        # geometry check will still report an infeasible endpoint instead of
        # silently flying through an obstacle.
        chosen = dict(
            center=[float(home[0]), float(home[1])],
            radius=float(radius),
            separation_m=None,
            preferred_separation_m=round(preferred_separation, 3),
            relaxed=True,
        )
    else:
        center, separation = max(
            clear_candidates,
            key=lambda item: (
                item[1],
                -math.dist(item[0], home),
                -item[0][0],
                -item[0][1],
            ),
        )
        chosen = dict(
            center=[float(center[0]), float(center[1])],
            radius=float(radius),
            separation_m=(
                None if math.isinf(separation) else round(separation, 3)
            ),
            preferred_separation_m=round(preferred_separation, 3),
            relaxed=True,
        )
    allocations[pid] = chosen
    return dict(chosen)


def step_member(fleet,member,st,delivery,now,waiting=False):
    """The progress-only modes use the same physical controllers and ledger."""
    from behavior_runtime import AgentState
    motion_base=max(0.0,float(now)-1.0)
    kind=delivery['kind'];subject=SimpleNamespace(kind=kind,motion_spec=delivery.get('motion',{}))
    limits=limits_for(subject,delivery['speed'])
    fixed=not limits.can_pivot
    agent=member.get('_profile_agent')
    if member.get('_profile_waiting')!=waiting:
        agent=None
    goal=member['goal'];target=(goal['x'],goal['y'])
    altitude=float(goal.get('z') or st['z']) if delivery['can_climb'] else 0.0
    member['air_altitude']=altitude
    router=(getattr(fleet.nav,'air_motion_router',None) if delivery['can_climb'] else None) or getattr(fleet.nav,'route_router',None)
    if agent is None:
        agent=AgentState(pid=member['wire']['command']['worker_id'],x=st['pos'][0],y=st['pos'][1],
            z=st['z'],yaw=st['yaw'],kind=kind,can_climb=delivery['can_climb'],altitude=altitude,
            speed=delivery['speed'],motion_spec=delivery.get('motion',{}),air_v=max(limits.min_continuous_speed,st.get('_motion_v',0)),
            ground_v=st.get('_motion_v',0) if limits.can_pivot else 0.0)
        path=router.route(st['pos'],target,delivery['can_climb'],altitude_m=altitude,platform=agent).path if not waiting and router else [st['pos'],target]
        agent.path=[list(p) for p in path];agent.follow=SimpleNamespace(index=1,done=False)
        agent.target=target
        member['_profile_agent']=agent;member['_profile_waiting']=waiting
    for k in range(10):
        before=(agent.x,agent.y,agent.z,agent.yaw)
        motion_state=snapshot_motion(agent)
        traffic=getattr(fleet,'traffic',None)
        if waiting:
            if fixed:
                if agent.loiter is None:
                    agent.loiter=AirLoiter(
                        st['pos'], delivery['speed'],
                        radius=max(1.0,limits.min_turn_radius),
                        max_yaw_rate=limits.max_yaw_rate,
                        min_speed=limits.min_continuous_speed,
                        initial_speed=agent.air_v,
                        max_accel=limits.max_accel,
                        max_decel=limits.max_decel,
                        safe_transition=_transition_guard(router, agent))
                pose,_=agent.loiter.step(Pose(*before),.1)
                agent.x,agent.y,agent.yaw=pose.x,pose.y,pose.yaw
                agent.air_v=agent.loiter.current_speed
        elif fixed:
            advance_fixed_wing(
                agent, .1, delivery['speed'],
                segment_free=segment_checker(router,agent))
            if (agent.follow.done
                    or math.dist((agent.x,agent.y),target)<=max(20.0,agent.speed*.4)):
                member['xy_reached']=True
        else:
            peers=(traffic.subjects(motion_base+k*.1,exclude=(agent.pid,))
                   if traffic else [])
            was_recovering = bool(getattr(agent,'replan_after_stop',False))
            if was_recovering and router:
                if recover_traffic(agent,peers,router,motion_base+k*.1):
                    agent.replan_after_stop=False
                    fleet.behavior_events.append(dict(kind='traffic_route_adjusted',
                        pid=agent.pid,recorded_at_sim_s=now,path=agent.path))
                    desired=safe_speed(agent,peers,agent.speed)
                else:
                    desired=0.0
            else:
                desired=traffic_speed(fleet,agent,router,target,motion_base+k*.1)
            advance_stoppable(agent,.1,desired,segment_free=segment_checker(router,agent),context=id(router))
            if not was_recovering and getattr(agent,'replan_after_stop',False) and router:
                agent.replan_after_stop=False
                agent.path=router.route((agent.x,agent.y),target,delivery['can_climb'],altitude_m=altitude,platform=agent).path
                agent.follow=SimpleNamespace(index=1,done=False)
            member['xy_reached']=agent.follow.done
        agent.z=approach(agent.z,altitude,(limits.max_climb_rate if altitude>=agent.z else limits.max_descent_rate)*.1)
        after=(agent.x,agent.y,agent.z,agent.yaw)
        if router and not router.profile_segment_free(before[:2],after[:2],agent,before[2],after[2]):
            raise ConstraintViolation('platform_envelope_blocked')
        budget=st.get('_mission_budget')
        traffic=getattr(fleet,'traffic',None)
        if traffic:
            try:
                traffic.check(agent.pid,kind,motion_base+k*.1,.1,before,after,exclude=(agent.pid,))
            except TrafficConflict as exc:
                restore_motion(agent,motion_state)
                if not hold_for_traffic(agent):
                    raise
                peers=(traffic.subjects(motion_base+k*.1,exclude=(agent.pid,))
                       if traffic else [])
                blocker=next((peer for peer in peers if peer.pid==exc.other_pid),None)
                if recover_traffic(agent,peers,router,motion_base+k*.1,blocker=blocker):
                    fleet.behavior_events.append(dict(kind='traffic_route_adjusted',
                        pid=agent.pid,recorded_at_sim_s=now,path=agent.path,
                        mode='traffic_yield'))
                after=before
                if traffic:
                    traffic.commit(agent.pid,motion_base+k*.1,.1,before,before)
                if budget:budget.charge(motion_base+(k+1)*.1,before,before)
                st['pos'],st['z'],st['yaw']=(agent.x,agent.y),agent.z,agent.yaw
                st['_motion_v']=agent.air_v if fixed else agent.ground_v
                st['_motion_target']=target
                st['battery']=st['battery']
                fleet.motion_offsets[agent.pid]=(k+1)*.1
                wait_mark=int(getattr(agent,'_traffic_wait',0.0)*10)
                if wait_mark!=getattr(agent,'_traffic_wait_event_mark',-1):
                    agent._traffic_wait_event_mark=wait_mark
                    fleet.behavior_events.append(dict(kind='traffic_yield',pid=agent.pid,
                        other_pid=exc.other_pid,held=True,recorded_at_sim_s=now))
                if fleet.motion_recorder:
                    fleet.motion_recorder(agent.pid,motion_base+k*.1,.1,
                        'work' if member['charged'] else 'travel',before,before,
                        member['wire']['command'])
                continue
        if budget:budget.charge(motion_base+(k+1)*.1,before,after)
        if traffic:traffic.commit(agent.pid,motion_base+k*.1,.1,before,after)
        st['pos'],st['z'],st['yaw']=(agent.x,agent.y),agent.z,agent.yaw
        st['_motion_v']=agent.air_v if fixed else agent.ground_v
        st['_motion_target']=target
        st['battery']=max(0.0,st['battery']-math.dist(before[:3],after[:3])/max(agent.speed,.01)*delivery['move_cost'])
        if not waiting and member.get('xy_reached') and abs(agent.z-altitude)<.01:member['charged']=True
        fleet.motion_offsets[agent.pid]=(k+1)*.1
        if fleet.motion_recorder:fleet.motion_recorder(agent.pid,motion_base+k*.1,.1,'work' if member['charged'] else 'travel',before,after,member['wire']['command'])


# Ground vehicles can park near their own start. A congested deployment
# also admits safe stops near the local parking rows after progress stalls.
HOME_PARKING_M = 10.0
LOCAL_ROW_M = 60.0
PARKING_BUFFER_M = 30.0
PARKING_WAIT_S = 10.0


def _parking_ready(fleet, pid, st, now, *, blocked=False):
    homes = getattr(fleet, 'ground_homes', {})
    if pid not in homes:
        return False
    home, pos = homes[pid], st['pos']
    distance = math.dist(home, pos)
    if distance <= HOME_PARKING_M:
        return True
    if distance > LOCAL_ROW_M:
        st.pop('_parking_watch', None)
        return False
    local = [p for p in homes.values() if math.dist(home, p) <= LOCAL_ROW_M]
    if len(local) < 2:
        return False
    gap = math.hypot(*(max(min(axis)-value, value-max(axis), 0.)
                       for value, axis in zip(pos, zip(*local))))
    if gap > PARKING_BUFFER_M:
        st.pop('_parking_watch', None)
        return False
    best, last = st.setdefault('_parking_watch', (distance, now))
    if distance < best - RETURN_PROGRESS_M:
        st['_parking_watch'] = distance, now
        return blocked
    return blocked or now - last >= PARKING_WAIT_S


def _park_ground(fleet, pid, st, agent, router, now, start):
    # A stationary pose must pass the same obstacle and peer checks as motion.
    if (abs(agent.ground_v) > .05 or abs(agent.z) > 1e-6
            or math.dist(st['pos'], (agent.x, agent.y)) > 1e-6):
        return False
    pose = (agent.x, agent.y, agent.z, agent.yaw)
    if router and not router.profile_segment_free(pose[:2], pose[:2], agent, 0., 0.):
        return False
    traffic = getattr(fleet, 'traffic', None)
    if traffic:
        try:
            traffic.check(pid, agent.kind, start, .1, pose, pose, exclude=(pid,))
        except TrafficConflict:
            return False
    budget = st.get('_mission_budget')
    if budget:
        budget.charge(start + .1, pose, pose)
    if traffic:
        traffic.commit(pid, start, .1, pose, pose)
    if fleet.motion_recorder:
        fleet.motion_recorder(pid, start, .1, 'return', pose, pose, None)
    fleet.motion_offsets[pid] = start + .1 - max(0., now - 1.)
    position = list(pose[:2])
    home = list(fleet.home[pid])
    previous = fleet.return_state.get(pid) or {}
    if not previous:
        fleet.behavior_events.append(dict(kind='return_started', pid=pid,
            recorded_at_sim_s=now, path=[position, position], home=home))
    distance = round(math.dist(position, home), 3)
    fleet.return_state[pid] = dict(status='returned', stage='parked', home=home,
        started=previous.get('started', now), finished=start + .1,
        parked_at=position, home_offset_m=distance, motion_stopped=True)
    st['_motion_target'] = agent.target = tuple(position)
    st['_motion_v'] = agent.ground_v = 0.
    st.pop('_parking_watch', None)
    st.pop('_return_watch', None)
    fleet.behavior_events.append(dict(kind='return_completed', pid=pid,
        recorded_at_sim_s=now, landed=False, pos=position, home_offset_m=distance))
    fleet.behavior_events.append(dict(kind='return_sample', pid=pid,
        recorded_at_sim_s=now, phase='returned', pos=position, z=agent.z,
        yaw=agent.yaw, battery=st['battery']))
    return True


def step_return(fleet, pid, st, now, reserved):
    from behavior_runtime import AgentState
    motion_base=max(0.0,float(now)-1.0)
    profile=st.get('return_profile') or {}
    if not profile.get('enforce_profiles'):
        return False
    offset=min(1.0,fleet.motion_offsets.get(pid,0.0))
    if offset>=1.0-1e-7:
        return True
    state=fleet.return_state.get(pid)
    # A requester can park while its peer is still travelling to a yield bay.
    # Retire that obsolete diversion even when the bay has not been reached.
    yielding_for = state.get('yield_for') if state and state['status'] == 'returning' else None
    peer_terminal = yielding_for and fleet.return_state.get(yielding_for, {}).get(
        'status') in ('returned', 'recovered', 'failed', 'lost')
    if yielding_for and (peer_terminal or state.get('stage') == 'yield_hold'):
        peer = fleet.platforms.get(state['yield_for'])
        passage_start = state.get('passage_start')
        passage_direction = state.get('passage_direction')
        passage_clearance = state.get('passage_clearance')
        passed = peer is None
        if peer and passage_start and passage_direction and passage_clearance is not None:
            passed = ((float(peer['pos'][0])-float(passage_start[0]))*passage_direction[0]
                      + (float(peer['pos'][1])-float(passage_start[1]))*passage_direction[1]
                      > float(passage_clearance))
        if not peer_terminal and not passed:
            _pause_return_budget(fleet, pid, st, state, now)
            return True
        fleet.return_state.pop(pid, None)
        st.pop('_return_agent', None)
        st.pop('_return_watch', None)
        fleet.behavior_events.append(dict(kind='return_yield_finished', pid=pid,
            for_pid=state['yield_for'],
            reason='peer_terminal' if peer_terminal else 'passage_clear',
            recorded_at_sim_s=now))
        state = None
    if state and state['status'] != 'returning':
        if state.get('motion_stopped'):
            if state['status'] in ('returned', 'recovered'):
                budget = st.get('_mission_budget')
                if budget:
                    budget.finish_recovery(now)
            else:
                _pause_return_budget(fleet, pid, st, state, now)
        return True
    home=tuple(state.get('yield_target') or fleet.home[pid]) if state else fleet.home[pid]
    nav=st.get('_return_nav') or fleet.nav
    router=(getattr(nav,'air_motion_router',None) if profile['can_climb'] else None) or getattr(nav,'route_router',None)
    kind=profile['kind']
    limits=limits_for(SimpleNamespace(kind=kind,motion_spec=profile.get('motion',{})),profile['speed'])
    fixed=not limits.can_pivot
    waiting=pid in reserved and not st.get('withdrawing')
    key='_wait_agent' if waiting else '_return_agent'
    agent=st.get(key)
    can_park = (not waiting and not profile['can_climb'] and not st.get('withdrawing')
                and not (state and (state.get('yield_for') or state.get('passage_yield'))))
    parking = can_park and _parking_ready(fleet, pid, st, now)
    try:
        starting = agent is None
        if starting:
            agent=AgentState(pid=pid,x=st['pos'][0],y=st['pos'][1],z=st['z'],yaw=st['yaw'],
                kind=kind,can_climb=profile['can_climb'],altitude=st['z'],speed=profile['speed'],
                motion_spec=profile.get('motion',{}),
                air_v=max(limits.min_continuous_speed,st.get('_motion_v',0.0)),
                ground_v=st.get('_motion_v',0.0) if limits.can_pivot else 0.0)
            agent.follow=SimpleNamespace(index=1,done=False)
            agent.target=home
            st[key]=agent
            # Task patrol/occupation windows do not describe a stopped return
            # vehicle. Publish the return controller's own endpoint tolerance.
            st['_arrive_tol']=float(getattr(agent,'arrive_tol',0.0))
        if parking and abs(agent.ground_v) <= .05:
            if _park_ground(fleet, pid, st, agent, router, now, motion_base + offset):
                return True
            # Keep looking for a clear endpoint if this pose is occupied.
            parking = False
        if starting:
            if not waiting:
                recovery_mode = 'air_hold' if profile['can_climb'] else None
                recovery_altitude = st['z'] if profile['can_climb'] else None
                landing_center = tuple(home)
                if kind == 'QUAV':
                    from quad_coordination import recovery_center
                    landing_center = recovery_center(fleet, agent, home, router)
                    fleet.behavior_events.append(dict(
                        kind='quad_recovery_slot', pid=pid, recorded_at_sim_s=now,
                        home=list(home), center=list(landing_center)))
                landing_radius = max(60.0, limits.min_turn_radius + 4.0,
                    limits.min_continuous_speed/(.95*limits.max_yaw_rate)+1.0)
                recovery_speed = max(
                    float(limits.min_continuous_speed),
                    min(float(profile['speed']), 45.0),
                )
                stage = 'air_hold' if recovery_mode == 'air_hold' else 'approach'
                if fixed:
                    recovery_limits = limits_for(
                        SimpleNamespace(kind=kind,
                                        motion_spec=profile.get('motion', {})),
                        recovery_speed)
                    landing_radius = max(
                        landing_radius,
                        recovery_limits.min_turn_radius + 4.0,
                        recovery_speed
                        / max(.95 * recovery_limits.max_yaw_rate, 1e-9)
                        + 4.0,
                    )
                    landing_radius = max(104.0, landing_radius)
                    recovery_altitude = _allocate_recovery_altitude(
                        fleet, pid, st['z'], limits)
                    landing_center = tuple(_select_recovery_center(
                        fleet, pid, router, agent, home,
                        landing_radius, recovery_altitude))
                    stage = 'recovery_approach'
                    fleet.behavior_events.append(dict(
                        kind='air_recovery_selected', pid=pid,
                        recorded_at_sim_s=now, home=list(home),
                        center=[round(value, 3) for value in landing_center],
                        radius_m=round(landing_radius, 3),
                        recovery_altitude_m=recovery_altitude))
                yield_fields = {key: state[key] for key in (
                    'yield_for', 'yield_target', 'passage_start',
                    'passage_direction', 'passage_clearance')
                                if state and key in state}
                from formation_motion import recovery_path
                from interop.routing import NoRouteError
                try:
                    path = ((state.get('yield_path') if state else None)
                            or recovery_path(st, agent, landing_center, router)
                            or (router.route(st['pos'], landing_center, profile['can_climb'],
                                             altitude_m=st['z'], platform=agent).path
                                if router else [st['pos'], landing_center]))
                except NoRouteError:
                    if (can_park and _parking_ready(fleet, pid, st, now, blocked=True)
                            and _park_ground(fleet, pid, st, agent, router, now, motion_base + offset)):
                        return True
                    raise
                agent.path=[list(p) for p in path]
                agent.target=landing_center
                state=dict(
                    status='returning',
                    home=list(fleet.home[pid]),
                    started=now,
                    path=path,
                    index=1,
                    cruise=st['z'],
                    stage=stage,
                    landing_center=list(landing_center),
                    landing_radius=landing_radius,
                    recovery_mode=recovery_mode,
                    recovery_altitude=recovery_altitude,
                    recovery_speed=recovery_speed,
                    **yield_fields,
                )
                fleet.return_state[pid]=state
                st.pop('_return_watch', None)
                fleet.behavior_events.append(dict(kind='return_started',pid=pid,recorded_at_sim_s=now,path=path,home=list(home)))
        if not waiting:
            _check_return_progress(st, state, agent, now)
        elif state is not None:
            st.pop('_return_watch', None)
        phase='loiter' if waiting else 'return'
        for k in range(int(round(offset*10)),10):
            before=(agent.x,agent.y,agent.z,agent.yaw)
            motion_state=snapshot_motion(agent)
            completion=None
            traffic=getattr(fleet,'traffic',None)
            budget=st.get('_mission_budget')
            if (not waiting and fixed
                    and getattr(agent,'_return_loiter',False)
                    and agent.loiter is not None):
                peers_now=(traffic.subjects(motion_base+k*.1,exclude=(pid,))
                           if traffic else [])
                if recover_traffic(agent,peers_now,router,motion_base+k*.1):
                    if state['stage'] in ('recovery_approach','approach'):
                        # Transit yields resume the routed approach.
                        agent.loiter=None
                        agent._return_loiter=False
                        agent._traffic_wait=0.0
                        fleet.behavior_events.append(dict(
                            kind='traffic_route_adjusted',pid=pid,
                            recorded_at_sim_s=now,path=agent.path,
                            mode='traffic_yield'))
                    else:
                        # The traffic orbit is temporary.  Recovery must resume
                        # the certified stage orbit, not circle the avoidance
                        # centre while checking the original landing centre.
                        resume = agent._return_resume_loiter
                        resume.current_speed = agent.air_v
                        resume.turn_rate = agent.loiter.turn_rate
                        agent.loiter = resume
                        agent._return_resume_loiter = None
                        agent._return_loiter = False
                        agent._traffic_wait=0.0
                        fleet.behavior_events.append(dict(
                            kind='traffic_loiter_resumed', pid=pid,
                            recorded_at_sim_s=now,
                            center=list(resume.center), radius_m=resume.radius))
            if waiting:
                if fixed:
                    if agent.loiter is None:
                        agent.loiter=AirLoiter(st['pos'],profile['speed'],radius=max(1.0,limits.min_turn_radius),
                            max_yaw_rate=limits.max_yaw_rate,min_speed=limits.min_continuous_speed,
                            initial_speed=agent.air_v,max_accel=limits.max_accel,max_decel=limits.max_decel,
                            safe_transition=_transition_guard(router, agent))
                    pose,_=agent.loiter.step(Pose(*before),.1)
                    agent.x,agent.y,agent.yaw=pose.x,pose.y,pose.yaw
            elif fixed:
                if state['stage']=='recovery_approach':
                    # Enter the reserved vertical band during the approach.
                    # Waiting until orbit capture can put the climb through
                    # another aircraft's occupied recovery band right beside
                    # it, leaving neither horizontal motion nor a safe climb.
                    target_z=float(state['recovery_altitude'])
                    agent.z=approach(agent.z,target_z,
                        (limits.max_climb_rate if agent.z<target_z
                         else limits.max_descent_rate)*.1)
                if state['stage']=='recovery_approach':
                    capture_distance = (
                        2.0 * float(state['landing_radius']) + 60.0)
                    center = tuple(state['landing_center'])
                    if math.dist((agent.x,agent.y),tuple(home)) <= capture_distance:
                        tangent_center = _select_tangent_recovery_center(
                            fleet, pid, router, agent, tuple(home),
                            float(state['landing_radius']),
                            float(state['recovery_altitude']))
                        if tangent_center is not None:
                            center = tuple(tangent_center)
                            state['landing_center'] = list(center)
                            fleet.behavior_events.append(dict(
                                kind='air_recovery_capture_selected',
                                pid=pid,
                                recorded_at_sim_s=now,
                                home=list(home),
                                center=[round(value, 3)
                                        for value in center],
                                radius_m=round(
                                    float(state['landing_radius']), 3),
                                recovery_altitude_m=float(
                                    state['recovery_altitude']),
                            ))
                        state['stage']='safe_loiter'
                        recovery_speed = float(state.get(
                            'recovery_speed', limits.min_continuous_speed))
                        loiter_limits = limits_for(agent, recovery_speed)
                        agent.loiter=AirLoiter(
                            center,
                            recovery_speed,
                            radius=float(state['landing_radius']),
                            max_yaw_rate=loiter_limits.max_yaw_rate,
                            min_speed=recovery_speed,
                            initial_speed=agent.air_v,
                            max_accel=loiter_limits.max_accel,
                            max_decel=loiter_limits.max_decel,
                            safe_transition=_transition_guard(
                                router, agent,
                                altitude=state['recovery_altitude']),
                        )
                        pose,_=agent.loiter.step(Pose(*before),.1)
                        agent.x,agent.y,agent.yaw=(
                            pose.x,pose.y,pose.yaw)
                        agent.air_v=agent.loiter.current_speed
                    else:
                        advance_fixed_wing(
                            agent,.1,profile['speed'],
                            segment_free=segment_checker(router,agent))
                elif state['stage']=='safe_loiter':
                    phase='safe_loiter'
                    pose,_=agent.loiter.step(Pose(*before),.1)
                    agent.x,agent.y,agent.yaw=pose.x,pose.y,pose.yaw
                    agent.air_v=agent.loiter.current_speed
                    agent.z=approach(
                        agent.z,
                        float(state['recovery_altitude']),
                        (limits.max_climb_rate if agent.z<float(state['recovery_altitude']) else limits.max_descent_rate)*.1,
                    )
                    center=tuple(state['landing_center'])
                    radial=math.dist((agent.x,agent.y),center)
                    tangent=abs((agent.x-center[0])*math.cos(agent.yaw)+(agent.y-center[1])*math.sin(agent.yaw))
                    stable=(abs(agent.z-float(state['recovery_altitude']))<.01
                            and abs(radial-agent.loiter.radius)<=max(3.0,.03*agent.loiter.radius)
                            and tangent<=.2*max(radial,1)
                            and agent.air_v<=float(state.get(
                                'recovery_speed',
                                limits.min_continuous_speed))+.01)
                    state['hold_stable_s']=state.get('hold_stable_s',0.0)+.1 if stable else 0.0
                    ready=(state['hold_stable_s']>=5 if state['recovery_mode']=='air_hold'
                           else abs(agent.z-float(state['recovery_altitude']))<.01)
                    if ready and state['status']=='returning':
                        reason=('requested_airborne_recovery' if state['recovery_mode']=='air_hold'
                                else 'no_verified_landing_site_high_altitude_safe_loiter')
                        completion=dict(
                            status='recovered',
                            finished=motion_base+(k+1)*.1,
                            stage='safe_loiter',
                            landed=False,
                            reason=reason,
                        )
                elif state['stage']=='approach':
                    advance_fixed_wing(
                        agent,.1,profile['speed'],
                        segment_free=segment_checker(router,agent))
                    center = tuple(state.get('landing_center') or home)
                    if math.dist((agent.x,agent.y),center)<max(25.0,agent.speed):
                        state['stage']='capture'
                        landing_limits=limits_for(agent,limits.min_continuous_speed)
                        landing_radius = float(state.get(
                            'landing_radius',
                            max(60.0,landing_limits.min_turn_radius+4.0),
                        ))
                        agent.loiter=AirLoiter(center,limits.min_continuous_speed,radius=landing_radius,
                            max_yaw_rate=landing_limits.max_yaw_rate,min_speed=limits.min_continuous_speed,
                            initial_speed=agent.air_v,max_accel=limits.max_accel,max_decel=limits.max_decel,
                            safe_transition=_transition_guard(router, agent))
                elif state['stage'] in ('capture','hold_landing','landing','rollout'):
                    phase='landing'
                    if state['stage']=='rollout':
                        agent.loiter.min_speed=0.0
                        agent.loiter.speed=max(0.0,agent.air_v-limits.max_decel*.1)
                        # Ground rollout uses a speed ramp on the same heading circle.
                        agent.loiter.current_speed=agent.loiter.speed
                    agent.loiter.max_yaw_rate=limits_for(agent,max(limits.min_continuous_speed,agent.air_v)).max_yaw_rate
                    pose,_=agent.loiter.step(Pose(*before),.1)
                    agent.x,agent.y,agent.yaw=pose.x,pose.y,pose.yaw
                    agent.air_v=agent.loiter.current_speed or 0.0
                    if state['stage']=='capture':
                        center = tuple(state.get('landing_center') or home)
                        radial=math.hypot(agent.x-center[0],agent.y-center[1])
                        tangent=abs((agent.x-center[0])*math.cos(agent.yaw)+(agent.y-center[1])*math.sin(agent.yaw))
                        stable=(abs(radial-agent.loiter.radius)<=3 and tangent<=.15*max(radial,1) and agent.air_v<=limits.min_continuous_speed+.01)
                        state['capture_s']=state.get('capture_s',0.0)+.1 if stable else 0.0
                        if state['capture_s']>=5:
                            state['stage']='hold_landing'
                            fleet.behavior_events.append(dict(
                                kind='air_landing_wait',
                                pid=pid,
                                recorded_at_sim_s=now,
                                center=[
                                    round(value, 3)
                                    for value in state['landing_center']
                                ],
                            ))
                    elif state['stage']=='hold_landing':
                        state['stage']='landing'
                        fleet.behavior_events.append(dict(
                            kind='air_descent_started',
                            pid=pid,
                            recorded_at_sim_s=now,
                            z=round(agent.z, 3),
                        ))
                    elif state['stage']=='landing':
                        agent.z=max(0.0,agent.z-limits.max_descent_rate*.1)
                    if agent.z<=1e-9:state['stage']='rollout'
                    if state['stage']=='rollout' and agent.air_v<1e-8:
                        completion=dict(
                            status='returned',
                            finished=motion_base+(k+1)*.1,
                            stage='touchdown',
                            landed=True,
                            landing_offset_m=round(
                                math.hypot(
                                    agent.x-state['landing_center'][0],
                                    agent.y-state['landing_center'][1],
                                ), 3),
                        )
                else:
                    phase='landing'
                    advance_fixed_wing(
                        agent,.1,profile['speed'],
                        segment_free=segment_checker(router,agent))
            else:
                peers=(traffic.subjects(motion_base+k*.1,exclude=(pid,))
                       if traffic else [])
                yielding = _yield_return_passage(
                    fleet, agent, state, peers, router, motion_base+k*.1)
                was_recovering = bool(getattr(agent,'replan_after_stop',False))
                if yielding:
                    desired = safe_speed(agent, peers, agent.speed)
                elif was_recovering and router:
                    if recover_traffic(agent,peers,router,motion_base+k*.1):
                        agent.replan_after_stop=False
                        fleet.behavior_events.append(dict(kind='traffic_route_adjusted',
                            pid=pid,recorded_at_sim_s=now,path=agent.path))
                        desired=safe_speed(agent,peers,agent.speed)
                    else:
                        desired=0.0
                        agent._traffic_wait = getattr(agent, '_traffic_wait', 0.0) + .1
                        # A stale certificate can keep replan_after_stop set
                        # forever while recover_traffic keeps failing.  Try to
                        # open the lane by moving a settled returned body; if
                        # one moves, the recovery signature changes and the
                        # next tick can replan instead of timing out.
                        if agent._traffic_wait >= 3.0:
                            if not _request_return_yield(
                                    fleet, agent, peers, router,
                                    motion_base+k*.1):
                                if _start_return_escape(
                                        fleet, agent, peers, router, now):
                                    desired=agent.speed
                else:
                    desired=traffic_speed(fleet,agent,router,home,motion_base+k*.1)
                    priority_yield = getattr(agent, '_quad_yield_for', None)
                    yield_mark = (now, priority_yield)
                    if (priority_yield is not None and desired <= .05
                            and getattr(agent, '_quad_yield_event_mark', None)
                            != yield_mark):
                        agent._quad_yield_event_mark = yield_mark
                        fleet.behavior_events.append(dict(
                            kind='traffic_yield', pid=pid,
                            other_pid=priority_yield, held=True,
                            reason='quav_priority_return',
                            recorded_at_sim_s=now,
                        ))
                escaping = bool(getattr(agent, '_traffic_escape_active', False))
                curve_peers = tuple(peers) if not profile['can_climb'] else ()
                advance_stoppable(agent, .1, 0. if parking else desired,
                    segment_free=segment_checker(router, agent, curve_peers,
                                                 allow_departure=escaping),
                    context=(id(router), bool(curve_peers), escaping))
                if escaping and agent.follow.done:
                    if not _resume_return_after_escape(agent, router):
                        agent._traffic_escape_active = False
                if not was_recovering and getattr(agent,'replan_after_stop',False) and router:
                    agent.replan_after_stop=False
                    agent.path=router.route((agent.x,agent.y),agent.target,profile['can_climb'],altitude_m=agent.z,platform=agent).path
                    agent.follow=SimpleNamespace(index=1,done=False)
                if agent.follow.done and profile['can_climb']:
                    phase='air_hold'
                    completion=dict(
                        status='recovered',
                        finished=motion_base+(k+1)*.1,
                        stage='air_hold',
                        landed=False,
                        reason='requested_airborne_recovery',
                    )
            after=(agent.x,agent.y,agent.z,agent.yaw)
            if router and not router.profile_segment_free(before[:2],after[:2],agent,before[2],after[2]):
                restore_motion(agent,motion_state)
                moved=math.dist(before[:2],after[:2])>1e-9 or abs(after[2]-before[2])>1e-9
                if not moved:
                    raise ConstraintViolation('return_platform_envelope_blocked')
                stall=getattr(agent,'_envelope_stall_s',0.0)+.1
                agent._envelope_stall_s=stall
                if stall>10.0:
                    raise ConstraintViolation('return_platform_envelope_blocked')
                retry_t=motion_base+k*.1
                retry_peers=(traffic.subjects(retry_t,exclude=(pid,))
                             if traffic else [])
                if recover_traffic(agent,retry_peers,router,retry_t):
                    fleet.behavior_events.append(dict(
                        kind='traffic_route_adjusted',pid=pid,
                        recorded_at_sim_s=now,path=agent.path,
                        mode='envelope_yield'))
                after=before
                if traffic:traffic.commit(pid,retry_t,.1,before,before)
                if budget:budget.charge(motion_base+(k+1)*.1,before,before)
                st['pos'],st['z'],st['yaw']=(agent.x,agent.y),agent.z,agent.yaw
                st['_motion_v']=agent.air_v if fixed else agent.ground_v
                st['_motion_target']=agent.target
                fleet.motion_offsets[pid]=(k+1)*.1
                if fleet.motion_recorder:
                    fleet.motion_recorder(pid,retry_t,.1,phase,before,before,None)
                continue
            agent._envelope_stall_s=0.0
            if traffic:
                try:
                    traffic.check(pid,kind,motion_base+k*.1,.1,before,after,exclude=(pid,))
                except TrafficConflict as exc:
                    restore_motion(agent,motion_state)
                    peers=(traffic.subjects(motion_base+k*.1,exclude=(pid,))
                           if traffic else [])
                    blocker=next((peer for peer in peers
                                  if peer.pid==exc.other_pid),None)
                    if recover_traffic(agent,peers,router,motion_base+k*.1,blocker=blocker):
                        fleet.behavior_events.append(dict(
                            kind='traffic_route_adjusted',pid=pid,
                            recorded_at_sim_s=now,path=agent.path,
                            mode='traffic_yield'))
                        if fixed:
                            agent._traffic_wait=0.0
                            if (getattr(agent,'_return_loiter',False)
                                    and state['stage'] in (
                                        'recovery_approach','approach')):
                                agent.loiter=None
                                agent._return_loiter=False
                    elif fixed:
                        agent._traffic_wait=(
                            getattr(agent,'_traffic_wait',0.0)+.1)
                        if not getattr(agent,'_return_loiter',False):
                            agent._return_resume_loiter = agent.loiter
                            loiter_limits=limits_for(agent,limits.min_continuous_speed)
                            loiter_radius=max(
                                1.0,loiter_limits.min_turn_radius,
                                limits.min_continuous_speed
                                /(0.95*loiter_limits.max_yaw_rate)+1.0)
                            agent.loiter=AirLoiter(
                                (agent.x,agent.y),
                                limits.min_continuous_speed,
                                radius=loiter_radius,
                                max_yaw_rate=loiter_limits.max_yaw_rate,
                                min_speed=limits.min_continuous_speed,
                                initial_speed=agent.air_v,
                                max_accel=limits.max_accel,
                                max_decel=limits.max_decel,
                                safe_transition=_transition_guard(router,agent))
                            agent._return_loiter=True
                        pose,_=agent.loiter.step(Pose(*before),.1)
                        loiter_after=(pose.x,pose.y,before[2],pose.yaw)
                        if (router and not router.profile_segment_free(
                                before[:2],loiter_after[:2],agent,
                                before[2],loiter_after[2])):
                            agent.loiter=None
                            agent._return_loiter=False
                            raise exc
                        try:
                            traffic.check(pid,kind,motion_base+k*.1,.1,
                                          before,loiter_after,exclude=(pid,))
                        except TrafficConflict as loiter_exc:
                            if loiter_exc.other_pid!=exc.other_pid:
                                agent.loiter=None
                                agent._return_loiter=False
                                raise
                            agent._traffic_wait+=.1
                            agent.loiter.turn_rate=0.0
                            if agent._traffic_wait>30.0:
                                agent.loiter=None
                                agent._return_loiter=False
                                raise exc
                            wait_mark=int(agent._traffic_wait*10)
                            if wait_mark!=getattr(agent,'_traffic_wait_event_mark',-1):
                                agent._traffic_wait_event_mark=wait_mark
                                fleet.behavior_events.append(dict(kind='traffic_yield',pid=pid,
                                    other_pid=exc.other_pid,held=True,loiter=True,
                                    recorded_at_sim_s=now))
                            after=before
                            traffic.commit(pid,motion_base+k*.1,.1,before,before)
                            if budget:budget.charge(motion_base+(k+1)*.1,before,before)
                            st['pos'],st['z'],st['yaw']=(agent.x,agent.y),agent.z,agent.yaw
                            st['_motion_v']=agent.air_v
                            st['_motion_target']=home
                            fleet.motion_offsets[pid]=(k+1)*.1
                            if fleet.motion_recorder:
                                fleet.motion_recorder(pid,motion_base+k*.1,.1,phase,
                                    before,before,None)
                            continue
                        agent.x,agent.y,agent.yaw=pose.x,pose.y,pose.yaw
                        agent.air_v=agent.loiter.current_speed
                        agent.odometer+=math.dist(before[:2],loiter_after[:2])
                        after=loiter_after
                        traffic.commit(pid,motion_base+k*.1,.1,before,after)
                        if budget:budget.charge(motion_base+(k+1)*.1,before,after)
                        st['pos'],st['z'],st['yaw']=(agent.x,agent.y),agent.z,agent.yaw
                        st['_motion_v']=agent.air_v
                        st['_motion_target']=home
                        fleet.motion_offsets[pid]=(k+1)*.1
                        wait_mark=int(getattr(agent,'_traffic_wait',0.0)*10)
                        if wait_mark!=getattr(agent,'_traffic_wait_event_mark',-1):
                            agent._traffic_wait_event_mark=wait_mark
                            fleet.behavior_events.append(dict(kind='traffic_yield',pid=pid,
                                other_pid=exc.other_pid,held=False,loiter=True,
                                recorded_at_sim_s=now))
                        if fleet.motion_recorder:
                            fleet.motion_recorder(pid,motion_base+k*.1,.1,phase,
                                before,after,None)
                        continue
                    elif not hold_for_traffic(agent):
                        raise
                    after=before
                    traffic.commit(pid,motion_base+k*.1,.1,before,before)
                    if budget:budget.charge(motion_base+(k+1)*.1,before,before)
                    st['pos'],st['z'],st['yaw']=(agent.x,agent.y),agent.z,agent.yaw
                    st['_motion_v']=agent.air_v if fixed else agent.ground_v
                    st['_motion_target']=agent.target
                    fleet.motion_offsets[pid]=(k+1)*.1
                    wait_mark=int(getattr(agent,'_traffic_wait',0.0)*10)
                    if wait_mark!=getattr(agent,'_traffic_wait_event_mark',-1):
                        agent._traffic_wait_event_mark=wait_mark
                        fleet.behavior_events.append(dict(kind='traffic_yield',pid=pid,
                            other_pid=exc.other_pid,held=True,recorded_at_sim_s=now))
                    if fleet.motion_recorder:
                        fleet.motion_recorder(pid,motion_base+k*.1,.1,phase,
                            before,before,None)
                    continue
            if budget:budget.charge(motion_base+(k+1)*.1,before,after)
            if traffic:traffic.commit(pid,motion_base+k*.1,.1,before,after)
            st['pos'],st['z'],st['yaw']=(agent.x,agent.y),agent.z,agent.yaw
            st['_motion_v']=agent.air_v if fixed else agent.ground_v
            st['_motion_target']=agent.target
            fleet.motion_offsets[pid]=(k+1)*.1
            if fleet.motion_recorder:fleet.motion_recorder(pid,motion_base+k*.1,.1,phase,before,after,None)
            if completion is not None:
                state.update(completion)
                fleet.behavior_events.append(dict(
                    kind='return_completed',pid=pid,recorded_at_sim_s=now,
                    status=state['status'],landed=bool(state.get('landed')),
                    **({'recovery':state['recovery_mode'],'altitude_m':round(agent.z,3),'reason':state['reason']}
                       if state['status']=='recovered' else {'landing_offset_m':state['landing_offset_m']})))
                if state.get('recovery_mode')=='air_hold':
                    # User-requested simulation endpoint: retain airborne pose,
                    # stop here without another control step or budget charge.
                    state['motion_stopped']=True
                    state['last_airborne_update_s']=motion_base+(k+1)*.1
                    st['_motion_v']=0.0
                    agent.air_v=0.0
                    if budget:budget.finish_recovery(now)
                break
            if (not waiting and agent.follow.done and agent.z<1e-8
                    and not state.get('passage_yield')
                    and (not fixed or state['stage']=='taxi')):
                if state.get('yield_for'):
                    state['stage'] = 'yield_hold'
                    st['_motion_v'] = 0.0
                    fleet.behavior_events.append(dict(kind='return_yield_wait',
                        pid=pid, for_pid=state['yield_for'], recorded_at_sim_s=now))
                    break
                state.update(status='returned',finished=motion_base+(k+1)*.1)
                fleet.behavior_events.append(dict(kind='return_completed',pid=pid,recorded_at_sim_s=now,landed=profile['can_climb']))
                break
        fleet.behavior_events.append(dict(kind='return_sample',pid=pid,recorded_at_sim_s=now,
            phase=(
                state['status']
                if state and state['status'] in ('returned','recovered')
                else phase
            ),
            pos=list(st['pos']),z=st['z'],yaw=st['yaw'],battery=st['battery']))
    except (ConstraintViolation,ValueError) as exc:
        if agent is not None and 'motion_state' in locals():
            restore_motion(agent,motion_state)
        # Keep the last committed pose and recovery history. A rejected tick
        # must not leave controller velocity ahead of the published position,
        # or erase the distinction between airborne recovery and touchdown.
        failed=dict(state or {},status='failed',home=list(home),reason=str(exc),finished=now)
        fleet.return_state[pid]=failed
        fleet.behavior_events.append(dict(kind='return_failed',pid=pid,recorded_at_sim_s=now,
            reason=str(exc),pos=list(st['pos']),z=st['z'],yaw=st['yaw']))
        fleet.behavior_events.append(dict(kind='return_sample',pid=pid,recorded_at_sim_s=now,
            phase='return_failed',status='failed',pos=list(st['pos']),z=st['z'],
            yaw=st['yaw'],battery=st['battery']))
    return True
