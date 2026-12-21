"""The indexed topology check must preserve the exhaustive certificate."""
import math
import random
import unittest
from unittest.mock import patch

from behaviors import PatrolBehavior
from motion_contract import envelope


class PatrolTopologySweepTests(unittest.TestCase):
    def test_matches_exhaustive_nonlocal_distances_and_counts(self):
        behavior = PatrolBehavior.__new__(PatrolBehavior)
        rng = random.Random(17)
        routes = [[(rng.uniform(-50, 50), rng.uniform(-50, 50))
                   for _ in range(n)] for n in (4, 5, 8, 20, 40)]
        routes += [[(0, 0), (20, 0), (20, 20), (0, 20)],
                   [(0, 0), (20, 0), (20, 20), (0, 20), (0, 19.5), (20, 19.5)],
                   [(0, 0), (0, 0), (20, 20), (20, 0), (0, 20)]]
        for kind in ('UGV', 'TANK'):
            threshold = max(.5, .5 * envelope(kind)['footprint_radius_m'])
            for route in routes:
                with self.subTest(kind=kind, route=route):
                    gaps = [behavior._segment_distance(
                        route[i], route[(i+1) % len(route)],
                        route[j], route[(j+1) % len(route)])
                        for i in range(len(route)) for j in range(i+1, len(route))
                        if len({i, (i+1) % len(route), j, (j+1) % len(route)}) == 4]
                    actual = behavior._ground_route_topology(route, kind, None)
                    self.assertEqual(actual['self_intersections'], sum(g <= 1e-6 for g in gaps))
                    self.assertEqual(actual['near_parallel_segments'],
                                     sum(1e-6 < g < threshold for g in gaps))
                    self.assertEqual(actual['minimum_nonlocal_gap_m'], round(min(gaps), 3))

    def test_long_simple_route_avoids_quadratic_exact_distance_work(self):
        behavior = PatrolBehavior.__new__(PatrolBehavior)
        count = 1200
        route = [(5000*math.cos(n*2*math.pi/count), 5000*math.sin(n*2*math.pi/count))
                 for n in range(count)]
        original = behavior._segment_distance
        with patch.object(behavior, '_segment_distance', wraps=original) as distance:
            actual = behavior._ground_route_topology(route, 'UGV', None)
        self.assertTrue(actual['valid'])
        self.assertLess(distance.call_count, count*12)


if __name__ == '__main__':
    unittest.main()
