import math
from types import SimpleNamespace

import pytest

from behavior_runtime import AgentState, BehaviorRunner
from behaviors import Behavior
from city_nav import NavMap
from quad_coordination import pair_spacing, priority_yields, swept_distance
from traffic_contract import separated


class SharedStation(Behavior):
    def step(self, poses, t, dt):
        point = [0, 0] if t < 40 else [0, 20]
        return dict(targets={pid: point for pid in self.pids}, phase='station', done=False)


def test_disabled_quad_stays_frozen_and_releases_its_slot():
    core = runner({'a': (-20, 0), 'b': (20, 0)})
    agent = core.agents['a']
    agent.disabled = True
    core.behavior.report_loss('a', 0)
    before = (agent.x, agent.y, agent.z, agent.yaw)
    for _ in range(5):
        core.step()
    assert (agent.x, agent.y, agent.z, agent.yaw) == before
    assert all(peer.pid != 'a' for peer in core.quad_slots.agents())


def runner(starts, behavior_class=SharedStation, bounds=(-100, -100, 100, 100)):
    nav = NavMap(bounds, [])
    behavior = behavior_class(dict(job_id='quad', pos=[0, 0]), nav, list(starts),
                              params=dict(enforce_platform_profiles=True))
    return BehaviorRunner(nav, behavior, starts, speeds={pid: 4 for pid in starts},
                          caps={pid: dict(can_climb=True, kind='QUAV', start_z=30+index)
                                for index, pid in enumerate(starts)})


def check_sweeps(core, duration):
    minimum = math.inf
    for _ in range(duration):
        records = {}
        core.step(lambda pid, offset, dt, phase, before, after:
                  records.setdefault(offset, {}).update({pid: (before, after)}))
        for bodies in records.values():
            for first_id, first in bodies.items():
                for second_id, second in bodies.items():
                    if first_id >= second_id:
                        continue
                    distance = swept_distance(*first, *second)
                    minimum = min(minimum, distance)
                    assert separated(*first, core.agents[first_id], *second, core.agents[second_id])
    return minimum


def test_shared_goal_hover_and_replanning_use_distinct_stable_slots():
    core = runner({'a': (-40, 0), 'b': (40, 0)})
    assert check_sweeps(core, 100) >= 12 - 1e-6
    first, second = core.agents.values()
    assert math.dist(first.target, second.target) >= 12
    assert all(math.dist((a.x, a.y), a.target) < 1 for a in core.agents.values())
    positions = [(a.x, a.y) for a in core.agents.values()]
    check_sweeps(core, 60)
    assert positions == [(a.x, a.y) for a in core.agents.values()]


@pytest.mark.parametrize('offset', [0, 3])
def test_initial_overlap_recovers_monotonically_without_teleport(offset):
    core = runner({'a': (0, 0), 'b': (offset, 0)})
    assert core.events[0]['kind'] == 'quad_initial_violation'
    minimum = offset
    recovered = False
    for _ in range(30):
        before = {pid: (a.x, a.y) for pid, a in core.agents.items()}
        core.step()
        first, second = core.agents.values()
        current = math.dist((first.x, first.y), (second.x, second.y))
        if not recovered:
            assert current >= minimum - 1e-6
            minimum = current
        for pid, agent in core.agents.items():
            assert math.dist(before[pid], (agent.x, agent.y)) <= agent.speed + 1e-6
        recovered = recovered or core.quad_slots.recovery is None
    assert recovered
    assert any(event['kind'] == 'quad_initial_recovered' for event in core.events)


def test_crossing_segments_cannot_hide_between_samples_or_small_altitude_difference():
    assert not separated((-20, 0, 30, 0), (20, 0, 30, 0), 'QUAV',
                         (0, -20, 31, 0), (0, 20, 31, 0), 'QUAV')


def test_crossing_routes_yield_and_both_finish():
    class Crossing(Behavior):
        def step(self, poses, t, dt):
            return dict(targets=dict(a=[40, 0], b=[0, 40]), phase='crossing', done=False)

    core = runner({'a': (-40, 0), 'b': (0, -40)}, Crossing)
    assert check_sweeps(core, 60) >= 12 - 1e-6
    assert all(math.dist((a.x, a.y), a.target) < 1 for a in core.agents.values())


def test_dense_quav_priority_cannot_be_reversed_by_generic_crossing_rule(
        monkeypatch):
    """The higher pid yields even when the lower pid's geometry says yield."""
    import traffic_contract

    lower = AgentState(
        'rover_46', 0.0, 0.0, z=85.0, yaw=0.0, kind='QUAV',
        speed=20.0, air_v=20.0, target=(100.0, 0.0))
    higher = AgentState(
        'rover_50', 18.55, 0.0, z=85.0, yaw=0.0, kind='QUAV',
        speed=20.0, air_v=0.0, target=(100.0, 0.0))

    assert not priority_yields(lower, higher)
    assert priority_yields(higher, lower)
    monkeypatch.setattr(traffic_contract, 'right_of_way',
                        lambda *args, **kwargs: True)

    # Without the deterministic priority guard the patched generic crossing
    # rule would stop the lower pid as well, reproducing the patrol deadlock.
    assert traffic_contract.safe_speed(lower, [higher], 20.0, .1) > 0.0
    assert traffic_contract.safe_speed(higher, [lower], 20.0, .1) == 0.0

    # A bounded yield must eventually use its collision-certified escape path.
    higher._quad_yield_escape = True
    higher._traffic_escape_active = True
    assert not priority_yields(higher, lower)
    assert traffic_contract.safe_speed(higher, [lower], 20.0, .1) > 0.0


def test_quad_yield_escape_installs_collision_checked_detour():
    """A bounded QUAV yield must leave the frozen queue by a legal path."""
    import traffic_contract

    lower = AgentState(
        'rover_46', 0.0, 0.0, z=85.0, yaw=0.0, kind='QUAV',
        speed=20.0, air_v=0.0, target=(100.0, 0.0))
    higher = AgentState(
        'rover_50', 18.55, 0.0, z=85.0, yaw=0.0, kind='QUAV',
        speed=20.0, air_v=0.0, target=(140.0, 0.0))
    higher.path = [(higher.x, higher.y), (140.0, 0.0)]
    higher.follow = SimpleNamespace(index=1, done=False)
    higher._quad_yield_escape = True

    assert traffic_contract.recover_traffic(
        higher, [lower], None, 10.0, blocker=lower)
    assert higher._traffic_escape_active
    assert higher.path[-1] == (140.0, 0.0)
    assert traffic_contract.safe_speed(higher, [lower], 20.0, .1) > 0.0


def test_large_body_requires_larger_separation():
    normal = AgentState('a', 0, 0, kind='QUAV')
    large = AgentState('b', 0, 0, kind='QUAV', motion_spec=dict(
        envelope=dict(length_m=20, width_m=20, height_m=1,
                      horizontal_margin_m=2, vertical_margin_m=.25)))
    assert pair_spacing(normal, large) > pair_spacing(normal, normal)


def test_insufficient_known_space_rejects_slots():
    with pytest.raises(ValueError, match='quad_slots_infeasible'):
        core = runner({'a': (-7, 0), 'b': (7, 0)}, bounds=(-8, -8, 8, 8))
        core.step()


def test_three_aircraft_are_separated_in_area():
    core = runner({'a': (-40, 0), 'b': (40, 0), 'c': (0, 40)})
    assert check_sweeps(core, 35) >= 12 - 1e-6


def test_invalid_separation_configuration_fails_loading():
    from interop.platform_profiles import profile_for, validate_profiles
    profile = profile_for('QUAV')
    profile['separation']['horizontal_m'] = -1
    with pytest.raises(ValueError, match='separation.horizontal_m'):
        validate_profiles(dict(QUAV=profile), cross_platform=False)


def test_return_slots_avoid_existing_hovering_aircraft_and_reservations():
    from types import SimpleNamespace
    from quad_coordination import recovery_center
    fleet = SimpleNamespace(nav=NavMap((-100, -100, 100, 100), []), platforms={
        'a': dict(pos=[40, 0], return_profile=dict(kind='QUAV')),
        'b': dict(pos=[0, 0], return_profile=dict(kind='QUAV'))})
    first = AgentState('a', 40, 0, kind='QUAV', z=30)
    second = AgentState('b', 0, 0, kind='QUAV', z=31)
    slot = recovery_center(fleet, first, [0, 0], None)
    assert math.dist(slot, [0, 0]) >= 12
    another = recovery_center(fleet, second, [0, 0], None)
    assert math.dist(slot, another) >= 12


def test_unchanged_slot_preserves_the_supplied_route(monkeypatch):
    class Routed(Behavior):
        def step(self, poses, t, dt):
            return dict(targets=dict(a=[-20, 0], b=[20, 0]),
                        planned_routes=dict(a='approved-route'), phase='transit', done=False)

    core = runner({'a': (-40, 0), 'b': (40, 0)}, Routed)
    observed = {}
    monkeypatch.setattr(core, '_set_target', lambda agent, target, **kwargs:
                        observed.update({agent.pid: kwargs.get('planned_route')}))
    core._advance_behavior(0, .1)
    assert observed['a'] == 'approved-route'
