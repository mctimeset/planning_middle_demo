import heapq
import math
import random
import unittest
from unittest.mock import patch

from interop.routing import Router, NoRouteError, SparseThreatGrid


class ExactSearchTests(unittest.TestCase):
    def test_astar_matches_dijkstra_with_corner_rules_and_risk_cost(self):
        rng = random.Random(4102)
        for trial in range(60):
            router = Router.__new__(Router)
            router.nx = router.ny = 16
            router.x0 = router.y0 = 0
            router.cell_m = 1
            router._component_grids = {}
            router.risk_weight = 1 if trial % 2 else 0
            router.air_threats = []
            router.ground_threats = []
            router.ground_threat_grid = SparseThreatGrid(
                (node, .01) for node in range(256) if rng.random() < .15)
            router.air_threat_grid = SparseThreatGrid()
            blocked = bytearray(rng.random() < .25 for _ in range(256))
            blocked[0] = blocked[255] = 0
            queue = [(0.0, 0)]
            costs = {0: 0.0}
            while queue:
                cost, node = heapq.heappop(queue)
                if cost > costs[node]:
                    continue
                x, y = node % 16, node // 16
                for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1),
                               (-1, -1), (-1, 1), (1, -1), (1, 1)):
                    a, b = x + dx, y + dy
                    if not (0 <= a < 16 and 0 <= b < 16) or blocked[b*16+a]:
                        continue
                    if dx and dy and (blocked[y*16+a] or blocked[b*16+x]):
                        continue
                    neighbor = b*16+a
                    step = math.hypot(dx, dy)
                    step *= 1 + router.risk_weight * 1000 * router.ground_threat_grid[neighbor]
                    proposed = cost + step
                    if proposed < costs.get(neighbor, math.inf):
                        costs[neighbor] = proposed
                        heapq.heappush(queue, (proposed, neighbor))
            with patch.object(router, '_los_simplify', side_effect=lambda points, **kw: points):
                if 255 not in costs:
                    with self.assertRaises(NoRouteError):
                        router._astar((.5, .5), (15.5, 15.5), blocked=blocked)
                else:
                    path = router._astar((.5, .5), (15.5, 15.5), blocked=blocked)
                    actual = sum(math.dist(first, second) * (
                        1 + router.risk_weight * 1000 * router.ground_threat_grid[
                            int(second[1])*16+int(second[0])])
                        for first, second in zip(path, path[1:]))
                    self.assertAlmostEqual(actual, costs[255], places=7)


if __name__ == '__main__':
    unittest.main()
