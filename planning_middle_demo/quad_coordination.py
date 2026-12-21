"""Deterministic local simulation slots and conservative quadrotor yielding."""
import math

from interop.task_space import quad_spacing_m, separation_policy


def policy():
    return separation_policy()


def pair_spacing(first, second):
    return max(quad_spacing_m(first), quad_spacing_m(second))


def horizontal_vertical_clear(first, second):
    """Whether the configured vertical-layer rule separates a QUAV pair."""
    from motion_contract import envelope
    rules = policy()
    first_envelope = envelope(first)
    second_envelope = envelope(second)
    return (
        bool(rules.get('allow_vertical_layers', False))
        and abs(first.z - second.z) > max(
            float(rules.get('vertical_m', 10.0)),
            (first_envelope['height_m'] + second_envelope['height_m']) / 2
            + first_envelope['vertical_margin_m']
            + second_envelope['vertical_margin_m'],
        )
    )


def priority_yields(agent, other):
    """Return whether ``agent`` must yield under the deterministic QUAV order."""
    if agent.kind != 'QUAV' or other.kind != 'QUAV':
        return False
    if (getattr(agent, '_quad_yield_escape', False)
            or getattr(other, '_quad_yield_escape', False)
            or getattr(agent, '_traffic_escape_active', False)
            or getattr(other, '_traffic_escape_active', False)):
        return False
    if horizontal_vertical_clear(agent, other):
        return False
    gap = (
        math.dist((agent.x, agent.y), (other.x, other.y))
        - pair_spacing(agent, other)
    )
    close_horizon = max(2.0, agent.speed * 0.5)
    return str(agent.pid) > str(other.pid) and gap <= close_horizon


def swept_distance(first_start, first_end, second_start, second_end):
    delta = [first_start[axis] - second_start[axis] for axis in (0, 1)]
    velocity = [first_end[axis] - first_start[axis] - second_end[axis] + second_start[axis]
                for axis in (0, 1)]
    norm = sum(value * value for value in velocity)
    fraction = max(0.0, min(1.0, -sum(a*b for a, b in zip(delta, velocity)) / norm)) if norm else 0.0
    return math.hypot(*(delta[axis] + fraction * velocity[axis] for axis in (0, 1)))


class QuadSlots:
    def __init__(self, runner):
        self.runner = runner
        self.slots = {}
        self.recovery = None
        agents = self.agents()
        bad = [(first.pid, second.pid, math.dist((first.x, first.y), (second.x, second.y)))
               for index, first in enumerate(agents) for second in agents[index+1:]
               if math.dist((first.x, first.y), (second.x, second.y)) < pair_spacing(first, second)]
        if bad:
            center = [sum(getattr(a, axis) for a in agents)/len(agents) for axis in ('x', 'y')]
            self.recovery = {}
            radius = max(quad_spacing_m(a) for a in agents) * len(agents)
            for index, agent in enumerate(agents):
                direction = (agent.x-center[0], agent.y-center[1])
                norm = math.hypot(*direction)
                angle = math.atan2(direction[1], direction[0]) if norm > 1e-8 else 2*math.pi*index/len(agents)
                point = (center[0]+radius*math.cos(angle), center[1]+radius*math.sin(angle))
                if not self.clear(agent, point):
                    raise ValueError('quad_initial_recovery_infeasible: ' + agent.pid)
                self.recovery[agent.pid] = point
            for agent in agents:
                agent._quad_recovering = True
            runner.events.append(dict(kind='quad_initial_violation', t=0.0,
                                      pairs=bad, strategy='bounded_monotonic_departure'))

    def agents(self):
        return [agent for pid, agent in sorted(self.runner.agents.items())
                if agent.kind == 'QUAV' and not getattr(agent, 'disabled', False)]

    def clear(self, agent, point):
        from motion_contract import envelope
        from interop.geometry import point_in_polygon, point_segment_distance
        radius = float(envelope(agent)['footprint_radius_m'])
        bounds = self.runner.nav.bounds
        if not all(bounds[axis] + radius <= point[axis] <= bounds[axis+2] - radius for axis in (0, 1)):
            return False
        behavior = self.runner.behavior
        area = getattr(behavior, 'area', None) or behavior.params.get('area') or behavior.params.get('patrol_area') or behavior.params.get('defense_area')
        if (getattr(agent, '_external_response_active', False)
                or agent.pid in getattr(behavior, '_external_observer_targets', {})
                or agent.pid in getattr(behavior, '_attack_approach_targets', {})):
            # External response may leave the task polygon; map bounds,
            # obstacle clearance and peer spacing still constrain each slot.
            area = None
        if (behavior.kind == 'blockade'
                and agent.pid in getattr(behavior, 'air_pids', ())):
            # The containment polygon defines the ground control core. Its
            # explicitly configured airborne surveillance ring lies outside.
            # Known map bounds, threats and swept separation still apply.
            area = None
        if isinstance(area, dict):
            area = area.get('polygon')
        if area and (not point_in_polygon(point, area) or any(
                point_segment_distance(point, first, second) < radius
                for first, second in zip(area, area[1:] + area[:1]))):
            return False
        return self.runner._air_segment_clear(agent, point, point)

    def allocate(self, targets):
        agents = [agent for agent in self.agents() if targets.get(agent.pid) is not None]
        from interop.geometry import point_in_polygon, point_segment_distance
        from motion_contract import envelope
        behavior = self.runner.behavior
        area = (getattr(behavior, 'area', None) or behavior.params.get('area')
                or behavior.params.get('patrol_area') or behavior.params.get('defense_area'))
        if isinstance(area, dict):
            area = area.get('polygon')
        for agent in agents:
            responding = (agent.pid in getattr(behavior, '_external_observer_targets', {})
                          or agent.pid in getattr(behavior, '_attack_approach_targets', {}))
            if responding:
                agent._external_response_active = True
            elif getattr(agent, '_external_response_active', False):
                radius = float(envelope(agent)['footprint_radius_m'])
                positions = ((agent.x, agent.y), targets[agent.pid][:2])
                if not area or all(point_in_polygon(position, area) and all(
                        point_segment_distance(position, first, second) >= radius
                        for first, second in zip(area, area[1:] + area[:1]))
                        for position in positions):
                    agent._external_response_active = False
        if all(agent.pid in self.slots and self.slots[agent.pid][0] == tuple(targets[agent.pid][:2])
               and self.clear(agent, self.slots[agent.pid][1]) for agent in agents):
            cached = {agent.pid: self.slots[agent.pid][1] for agent in agents}
            if all(math.dist(cached[first.pid], cached[second.pid]) >= pair_spacing(first, second)
                   + first.arrive_tol + second.arrive_tol
                   for index, first in enumerate(agents) for second in agents[index+1:]):
                return cached
        assigned = {}
        for agent in agents:
            logical = tuple(targets[agent.pid][:2])
            previous = self.slots.get(agent.pid)
            spacing = max([quad_spacing_m(agent)] + [pair_spacing(agent, peer) for peer in agents])
            # A moving contact changes the logical target every tick.  The
            # previously certified station remains a valid fallback until a
            # clear, separated candidate is found; dropping it whenever the
            # target moved can strand a QUAV against a map or obstacle edge.
            candidates = [previous[1]] if previous else []
            candidates.append(logical)
            center = logical
            behavior = self.runner.behavior
            if (getattr(agent, '_external_response_active', False)
                    or agent.pid in getattr(behavior, '_external_observer_targets', {})
                    or agent.pid in getattr(behavior, '_attack_approach_targets', {})):
                from motion_contract import envelope
                margin = float(envelope(agent)['footprint_radius_m']) + 1e-6
                bounds = self.runner.nav.bounds
                center = tuple(max(bounds[axis] + margin,
                    min(bounds[axis+2] - margin, logical[axis])) for axis in (0, 1))
                candidates.append(center)
                # A contact can lie beyond known airspace or over an excluded
                # volume. Keep a certified current station as a bounded fallback.
                candidates.append((agent.x, agent.y))
                if previous and previous[1] != (agent.x, agent.y):
                    candidates.append(previous[1])
            for ring in range(1, len(agents) + 2):
                for column in range(-ring, ring+1):
                    for row in range(-ring, ring+1):
                        if max(abs(column), abs(row)) == ring:
                            candidates.append((center[0] + column*spacing, center[1] + row*spacing))
            candidates = sorted(enumerate(candidates), key=lambda item: (
                0 if previous and item[1] == previous[1] and previous[0] == logical else 1,
                math.dist(item[1], logical), math.dist(item[1], (agent.x, agent.y)), item[0]))
            for _index, point in candidates:
                if (self.clear(agent, point) and all(math.dist(point, peer_point) >=
                    pair_spacing(agent, self.runner.agents[peer_id]) + agent.arrive_tol + self.runner.agents[peer_id].arrive_tol
                    for peer_id, peer_point in assigned.items())):
                    assigned[agent.pid] = point
                    self.slots[agent.pid] = (logical, point)
                    break
            else:
                raise ValueError('quad_slots_infeasible: %s needs %.2f m spacing inside known free space; '
                                 'target=%s current=%s external=%s active=%s previous=%s '
                                 'assigned=%s clear_logical=%s clear_current=%s phase=%s'
                                 % (agent.pid, spacing, logical, (agent.x, agent.y),
                                    agent.pid in getattr(behavior, '_external_observer_targets', {}),
                                    getattr(agent, '_external_response_active', False),
                                    previous, assigned, self.clear(agent, logical),
                                    self.clear(agent, (agent.x, agent.y)),
                                    behavior.phase))
        return assigned

    def update(self, targets, t):
        if self.recovery is not None:
            agents = self.agents()
            if all(math.dist((a.x, a.y), (b.x, b.y)) >= pair_spacing(a, b)
                   for index, a in enumerate(agents) for b in agents[index+1:]):
                self.recovery = None
                self.slots.clear()
                for agent in agents:
                    agent._quad_recovering = False
                self.runner.events.append(dict(kind='quad_initial_recovered', t=t))
            elif t >= float(policy().get('wait_timeout_s', 60.0)):
                raise ValueError('quad_initial_recovery_timeout')
            else:
                return dict(self.recovery)
        return self.allocate(targets)


def speed_limit(agent, peers, desired, dt):
    from vehicle_kinematics import limits_for
    target = getattr(agent, 'target', None)
    agent._quad_yield_for = None
    if (getattr(agent, '_quad_yield_escape', False)
            or getattr(agent, '_traffic_escape_active', False)):
        return desired
    if target is None or getattr(agent, '_quad_recovering', False):
        return desired
    def next_point(subject, fallback):
        path = getattr(subject,'path',None) or []
        index = int(getattr(getattr(subject,'follow',None),'index',1))
        return path[min(index,len(path)-1)] if path else fallback
    leg_target = next_point(agent,target)
    direction = (leg_target[0]-agent.x, leg_target[1]-agent.y)
    length = math.hypot(*direction)
    if length < 1e-8:
        return desired
    unit = [value / length for value in direction]
    decel = limits_for(agent, agent.speed).max_decel
    for other in peers:
        if other.pid == agent.pid or other.kind != 'QUAV' or getattr(other, 'disabled', False):
            continue
        required = pair_spacing(agent, other)
        gap = math.dist((agent.x, agent.y), (other.x, other.y)) - required
        vertical_clear = horizontal_vertical_clear(agent, other)
        # Once two QUAVs are within half a second of the 12 m horizontal
        # envelope, the higher pid gives way before the pair reaches the
        # boundary.  Waiting for the swept gate alone lets both bodies arrive
        # at the threshold together; each then rejects the other's recovery
        # rotation and neither can depart.  This priority is deterministic and
        # is disabled when the configured vertical-layer rule grants clear
        # separation.
        if priority_yields(agent, other):
            desired = 0.0
            agent._quad_yield_for = other.pid
            continue
        peer_target = getattr(other, 'target', None)
        peer_speed = max(abs(getattr(other, 'ground_v', 0.0)), abs(getattr(other, 'air_v', 0.0)))
        parked = not peer_target or math.dist((other.x, other.y), peer_target[:2]) < .5
        horizon = max(2.0, agent.speed / decel + 2.0)
        if peer_target and agent.pid > other.pid:
            peer_leg = next_point(other,peer_target)
            peer_delta = (peer_leg[0]-other.x, peer_leg[1]-other.y)
            cross = direction[0]*peer_delta[1] - direction[1]*peer_delta[0]
            if abs(cross) > 1e-8:
                delta = (other.x-agent.x, other.y-agent.y)
                own_fraction = (delta[0]*peer_delta[1]-delta[1]*peer_delta[0])/cross
                peer_fraction = (delta[0]*direction[1]-delta[1]*direction[0])/cross
                if 0 <= own_fraction <= 1 and 0 <= peer_fraction <= 1:
                    available = max(0.0, own_fraction*length - required - agent.speed*dt)
                    desired = min(desired, max(0.0, math.sqrt(2*decel*available) - decel*dt))
        peer_end = (other.x + math.cos(other.yaw)*peer_speed*horizon,
                    other.y + math.sin(other.yaw)*peer_speed*horizon)
        own_end = (agent.x + unit[0]*min(length, desired*horizon),
                   agent.y + unit[1]*min(length, desired*horizon))
        if swept_distance((agent.x, agent.y), own_end, (other.x, other.y), peer_end) < required:
            if parked or agent.pid > other.pid:
                available = max(0.0, gap - agent.speed*dt)
                desired = min(desired, max(0.0, math.sqrt(2*decel*available) - decel*dt))
    return desired


def recovery_center(fleet, agent, home, router):
    allocations = getattr(fleet, '_quad_recovery_slots', None)
    if allocations is None:
        allocations = fleet._quad_recovery_slots = {}
    spacing = quad_spacing_m(agent)
    bounds = getattr(fleet.nav, 'bounds', None)
    from motion_contract import envelope
    radius = envelope(agent)['footprint_radius_m']
    candidates = [tuple(home)]
    for ring in range(1, len(fleet.platforms)+2):
        candidates.extend((home[0]+column*spacing, home[1]+row*spacing)
                          for column in range(-ring, ring+1) for row in range(-ring, ring+1)
                          if max(abs(column), abs(row)) == ring)
    for point in candidates:
        if bounds is None and point != tuple(home):
            continue
        if bounds is not None and not all(bounds[axis]+radius <= point[axis] <= bounds[axis+2]-radius for axis in (0, 1)):
            continue
        if any(math.dist(point, other_point) < spacing
               for other_id, other_point in allocations.items() if other_id != agent.pid):
            continue
        if any(math.dist(point, state['pos']) < spacing
               for other_id, state in fleet.platforms.items()
               if other_id != agent.pid and (state.get('return_profile') or {}).get('kind') == 'QUAV'):
            continue
        if router and not router.profile_segment_free(point, point, agent, agent.z, agent.z):
            continue
        allocations[agent.pid] = point
        return point
    raise ValueError('quad_recovery_slot_infeasible: ' + agent.pid)
