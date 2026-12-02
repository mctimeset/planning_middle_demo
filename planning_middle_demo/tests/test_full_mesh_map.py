import unittest
import math
import random
import json
from types import SimpleNamespace

import workbench_server as server
from interop.message import parse_message
from interop.mesh_maps import validate_positions
from interop.routing import Router
from interop.urban_maps import apply_map_to_formation, load_map, scene_geometry


class FullMeshMapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.message, formation = server.interop_inputs_for('interop_overture_navigation')
        cls.formation, cls.geometry = apply_map_to_formation(formation, 'overture_full')
        cls.scenario = parse_message(cls.message, cls.formation)

    def test_full_geometry_and_historical_snapshot(self):
        doc = load_map('overture_full')
        self.assertEqual(len({item['building_id'] for item in doc['buildings']}), 18477)
        self.assertEqual(len(self.geometry['roads']), 216579)
        self.assertLess(self.geometry['bounds'][0], -1800)
        self.assertGreater(self.geometry['bounds'][3], 2400)
        self.assertEqual(scene_geometry(self.formation['meta'])['bounds'], self.geometry['bounds'])
        self.assertNotIn('map_geometry_snapshot', self.formation['meta'])
        self.assertLess(len(json.dumps(self.formation)), 32 << 20)
        invalid_meta = dict(self.formation['meta'], map_geometry_sha256='invalid')
        with self.assertRaisesRegex(ValueError, '快照校验失败'):
            scene_geometry(invalid_meta)
        self.assertTrue(any(min(point[1] for point in item['polygon']) > 1000
                            for item in self.geometry['buildings']))

    def test_all_default_entries_use_full_map(self):
        for key in ('interop_containment', 'interop_hold', 'interop_patrol',
                    'interop_recon', 'interop_asl', 'interop_overture_navigation'):
            self.assertEqual(server.validate_config(dict(scenario=key))['map_id'], 'overture_full')

    def test_far_buildings_obstruct_low_air_but_not_high_air(self):
        router = Router(self.scenario, [])
        building = next(item for item in self.geometry['buildings']
                        if min(point[1] for point in item['polygon']) > 1000
                        and item['height_m'] >= 10)
        polygon = building['polygon']
        point = tuple(sum(vertex[axis] for vertex in polygon) / len(polygon)
                      for axis in (0, 1))
        self.assertFalse(router.point_free(point, is_air=True, altitude_m=1))
        self.assertTrue(router.point_free(point, is_air=True, altitude_m=10000))
        self.assertLess(router.nx * router.ny, 25000000)

    def test_full_deployment_and_outside_map_rejection(self):
        validate_positions(self.scenario)
        original = self.scenario.platforms[0].position
        try:
            self.scenario.platforms[0].position = (3000, 0)
            with self.assertRaisesRegex(ValueError, '超出地图运行区'):
                validate_positions(self.scenario)
        finally:
            self.scenario.platforms[0].position = original

    def test_navigation_outside_old_local_extent(self):
        from interop.random_tasks import _candidate_nodes
        from interop.runtime import nav_from_scenario
        nodes, _, _ = _candidate_nodes('overture_full')
        nav = nav_from_scenario(self.scenario)
        candidates = [point for point in nodes if point[1] > 1000 and nav.free(point)]
        start, goal = next((first, second) for first in candidates
                           for second in candidates
                           if 30 < math.dist(first, second) < 100
                           and nav.segment_free(first, second))
        route = nav.route_router.route(start, goal)
        self.assertGreater(route.length_m, 30)
        self.assertTrue(all(point[1] > 250 for point in route.path))
        self.assertTrue(all(nav.segment_free(first, second)
                            for first, second in zip(route.path, route.path[1:])))


class ScanlineRasterTests(unittest.TestCase):
    def test_row_components_match_four_neighbor_flood_fill(self):
        from collections import deque
        rng = random.Random(820)
        router = Router.__new__(Router)
        router.nx = router.ny = 20
        router._component_grids = {}
        blocked = bytearray(rng.random() < 0.4 for _ in range(400))
        labels = {}
        for start in range(400):
            if blocked[start] or start in labels:
                continue
            pending = deque([start])
            labels[start] = start
            while pending:
                current = pending.popleft()
                column, row = current % 20, current // 20
                for next_column, next_row in ((column-1,row), (column+1,row),
                                             (column,row-1), (column,row+1)):
                    neighbor = next_row*20+next_column
                    if 0 <= next_column < 20 and 0 <= next_row < 20 and not blocked[neighbor] and neighbor not in labels:
                        labels[neighbor] = start
                        pending.append(neighbor)
        for _ in range(500):
            first, second = rng.randrange(400), rng.randrange(400)
            self.assertEqual(router._connected((first%20,first//20), (second%20,second//20), blocked),
                             first in labels and second in labels and labels[first] == labels[second])

    def test_concave_polygons_match_exact_distance_at_multiple_resolutions(self):
        from interop.routing import _polygon_distance
        rng = random.Random(501)
        polygons = []
        for center in ((-9, -7), (8, 6)):
            polygons.append([(center[0]+math.cos(index*math.pi/4)*radius,
                              center[1]+math.sin(index*math.pi/4)*radius)
                             for index, radius in enumerate(rng.uniform(2, 7) for _ in range(8))])
        for cell in (0.75, 1.0, 3.0):
            for margin in (0.0, 0.2, 1.5):
                scene = SimpleNamespace(cell_size_m=1, platforms=[],
                    meta=dict(grid_cell_m=cell, grid_margin_m=margin,
                              grid_bounds_m=[-20,-20,20,20]),
                    constraints=[dict(type='no_go', applies_to='all',
                                      area=dict(polygon=polygon)) for polygon in polygons])
                router = Router(scene, [])
                blocked = router._ensure_grid()[0]
                for row in range(router.ny):
                    for column in range(router.nx):
                        point = router._center(column, row)
                        self.assertEqual(bool(blocked[row*router.nx+column]),
                            any(_polygon_distance(point, polygon) < margin+1e-9 for polygon in polygons),
                            (point, cell, margin))


if __name__ == '__main__':
    unittest.main()
