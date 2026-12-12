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
