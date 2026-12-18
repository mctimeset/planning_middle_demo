"""Ground patrol loops must stay unambiguous for online arc tracking."""
from types import SimpleNamespace

from behaviors import PatrolBehavior
from city_nav import NavMap


class _ClearProfile:
    def profile_segment_free(self, start, end, kind):
        return True


def _behavior():
    nav = NavMap((-100, -100, 100, 100), [])
    nav.enforce_platform_profiles = True
    return PatrolBehavior(
        dict(job_id="PATROL", pos=[0, 0]),
        nav,
        ["ground"],
        dict(waypoints=[[0, 0], [40, 0], [40, 30], [0, 30]]),
    )


def test_ambiguous_city_tour_uses_ordered_certified_checkpoints(monkeypatch):
    behavior = _behavior()
    behavior.nav.route_router = _ClearProfile()
    route = [(0, 0), (40, 0), (40, 30), (0, 30)]
    bad = dict(valid=False, short_segments=0, reversals=0, self_intersections=1,
               near_parallel_segments=1, minimum_nonlocal_gap_m=0)
    monkeypatch.setattr(behavior, '_ground_inset_route', lambda *a, **k: route)
    monkeypatch.setattr(behavior, '_ground_route_topology', lambda *a, **k: bad)
    monkeypatch.setattr(behavior, '_ground_tour_route', lambda *a, **k: [])
    monkeypatch.setattr(behavior, '_repair_ground_route', lambda *a, **k: route)
    monkeypatch.setattr(behavior, '_thin_ground_route', lambda points, *a, **k: (points, 10))
    monkeypatch.setattr(behavior, '_simplify_ground_route', lambda points, *a, **k: (points, False))
    behavior.set_platform_caps({'ground': dict(kind='UGV', can_climb=False)})
    assert 'ground' in behavior.ground_checkpoint_routes
    assert behavior._patrol_lookahead('ground', (0, 0), route, 0) == (40, 0)
    monkeypatch.setattr(behavior, '_track_ground_arc', lambda *a: (_ for _ in ()).throw(AssertionError('arc projection used')))
    behavior.set_phase('巡逻')
    output = behavior.step({'ground': (0, 0, 0)}, 1, 1)
    assert output['targets']['ground'] == (40, 0)


def test_patrol_route_removes_duplicate_samples_and_keeps_a_simple_loop():
    behavior = _behavior()
    route = [
        (0, 0), (10, 0), (20, 0), (20, 0), (40, 0),
        (40, 10), (40, 20), (40, 30),
        (30, 30), (20, 30), (10, 30), (0, 30),
        (0, 20), (0, 10), (0, 0),
    ]

    simplified, changed = behavior._simplify_ground_route(
        route, "UGV", _ClearProfile())
    topology = behavior._ground_route_topology(
        simplified, "UGV", _ClearProfile())

    assert changed
    assert len(simplified) == 4
    assert simplified[0] != simplified[-1]
    assert topology["valid"]
    assert topology["short_segments"] == 0
    assert topology["reversals"] == 0
    assert topology["self_intersections"] == 0


def test_patrol_topology_flags_a_near_overlapping_return_leg():
    behavior = _behavior()
    route = [
        (0, 0), (40, 0), (40, 30), (0, 30),
        (0, 29.5), (40, 29.5), (40, 31), (0, 31),
    ]

    topology = behavior._ground_route_topology(
        route, "UGV", _ClearProfile())

    assert not topology["valid"]
    assert topology["near_parallel_segments"] > 0
