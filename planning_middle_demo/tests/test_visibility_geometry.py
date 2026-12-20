"""Polygonal, height-aware occlusion and immutable-map integration."""
import json
import random
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from attack_simulation import AttackSimulation, blocked
from attack_runtime import recorded_view
from visibility_geometry import VisibilityIndex, Volume, map_obstacles
from workbench_attack_geometry import inspection, viewport


class VisibilityTests(unittest.TestCase):
    def test_planning_gate_uses_air_height_and_constraint_domain(self):
        from types import SimpleNamespace
        from interop.model import Platform, Subtask
        from interop.gate import gate_platform, prepare_no_go
        zone = dict(type='no_go', applies_to='all', height_m=10,
                    area={'polygon': [[0, 0], [10, 0], [10, 10], [0, 10]]})
        scene = SimpleNamespace(constraints=[zone], meta={}, tasks=[])
        slot = Subtask('S', 'T', 1, 'T-SEC', {'point': [5, 5]}, {}, 10, 0, 100, 1)
        p = Platform('P', 41, 'QUAV', (-10, 0), 10, 3600, altitude_m=60)
        self.assertTrue(gate_platform(p, slot, scene, prepare_no_go(scene.constraints))[0])
        p.altitude_m = 10
        self.assertEqual(gate_platform(p, slot, scene)[1], 'NO_GO')
        p.platform_class = 'TANK'
        scene = SimpleNamespace(constraints=[dict(zone, applies_to='air')], meta={}, tasks=[])
        self.assertTrue(gate_platform(p, slot, scene)[0])

    def test_unnamed_obstacle_still_blocks_entities_without_geometry_ids(self):
        s = AttackSimulation([dict(id='A', kind='UGV', team='blue', position=[0, 0, 1]),
                              dict(id='B', kind='UGV', team='red', position=[20, 0, 1])],
                             [dict(bounds=[5, -2, 10, 2], height_m=10)])
        self.assertFalse(s.visible(s.entities['A'], s.entities['B']))
        self.assertEqual(s.blocker(s.entities['A'], s.entities['B'])['id'], 'OBSTACLE-0')
    def test_triangle_does_not_fill_its_bounding_box(self):
        o = dict(id='t', polygon=[[0, 0], [10, 0], [0, 10]], height_m=20)
        self.assertFalse(blocked([8, 8, 2], [12, 8, 2], o))
        self.assertTrue(blocked([-2, 2, 2], [8, 2, 2], o))

    def test_concave_courtyard_and_vertical_line(self):
        o = dict(polygon=[[0, 0], [10, 0], [10, 3], [3, 3], [3, 10], [0, 10]], height_m=20)
        self.assertFalse(blocked([5, 5, 0], [5, 5, 30], o))
        self.assertTrue(blocked([2, 2, 0], [2, 2, 30], o))

    def test_hole_in_polygon_is_open_but_boundary_is_solid(self):
        o = dict(polygon=[[0, 0], [20, 0], [20, 20], [0, 20]],
                 holes=[[[5, 5], [15, 5], [15, 15], [5, 15]]], height_m=10)
        self.assertFalse(blocked([7, 7, 2], [12, 12, 2], o))
        self.assertTrue(blocked([5, 7, 2], [5, 12, 2], o))
        self.assertTrue(blocked([7, 7, 2], [25, 7, 2], o))

    def test_height_clip_intersects_polygon_at_correct_fraction(self):
        o = dict(bounds=[0, 0, 10, 10], height_m=5)
        self.assertFalse(blocked([-10, 5, 0], [10, 5, 20], o))
        self.assertTrue(blocked([-10, 5, 20], [10, 5, 0], o))
        self.assertFalse(blocked([-10, 5, 6], [20, 5, 6], o))
        self.assertTrue(blocked([-10, 5, 5], [20, 5, 5], o))

    def test_negative_base_unknown_height_and_tangent(self):
        o = dict(bounds=[0, 0, 1, 1], base_z=-10, height_m=None)
        self.assertTrue(blocked([-1, 0, 10000], [2, 0, 10000], o))
        self.assertFalse(blocked([-1, 0, -11], [2, 0, -11], o))

    def test_nearest_blocker_and_whole_building_ignore(self):
        index = VisibilityIndex([dict(id='far', bounds=[8, -1, 9, 1], height_m=10),
                                 dict(id='b-1', owner_id='building', bounds=[3, -1, 4, 1], height_m=10)])
        self.assertEqual(index.blocker([0, 0, 1], [12, 0, 1])['owner_id'], 'building')
        self.assertEqual(index.blocker([0, 0, 1], [12, 0, 1], ['building'])['id'], 'far')

    def test_invalid_geometry_rejected(self):
        for o in (dict(polygon=[[0, 0], [1, 1], [2, 2]]),
                  dict(bounds=[0, 0, 1, 1], height_m=-1),
                  dict(polygon=[[0, 0], [1, float('nan')], [0, 2]])):
            with self.assertRaises(ValueError):
                Volume(o)

    def test_index_matches_exhaustive_intersections(self):
        rng = random.Random(981)
        obstacles = []
        for i in range(100):
            x, y = rng.uniform(-500, 500), rng.uniform(-500, 500)
            obstacles.append(dict(id=str(i), polygon=[[x, y], [x+10, y], [x+5, y+20]], height_m=15))
        index = VisibilityIndex(obstacles)
        for _ in range(40):
            a, b = [rng.uniform(-500, 500), rng.uniform(-500, 500), 2], [rng.uniform(-500, 500), rng.uniform(-500, 500), 30]
            expected = any(blocked(a, b, o) for o in obstacles)
            self.assertEqual(index.blocker(a, b) is not None, expected)

    def test_frozen_map_skips_water_and_virtual_zones(self):
        meta = dict(map_id='fixture', map_geometry_snapshot=dict(buildings=[dict(id='b0', building_id='building',
            polygon=[[0, 0], [10, 0], [0, 10]], height_m=12, height_method='floors_estimate')],
            roadside_obstacles=[dict(id='water', polygon=[[20, 0], [25, 0], [20, 10]], height_m=0)]))
        formation = dict(meta=meta, constraints=[dict(constraint_id='virtual', type='no_go', area={'polygon': [[0, 20], [10, 20], [0, 30]]})])
        data = {'_meta': {'interop': {'formation': formation}}}
        obstacles, info = map_obstacles(data, {})
        self.assertEqual([o['owner_id'] for o in obstacles], ['building'])
        self.assertEqual(info['estimated_heights'], 1)
        self.assertEqual(map_obstacles(data, {'use_map_geometry': False})[0], [])

    def test_preview_is_readonly_and_respects_cooldown(self):
        s = AttackSimulation([dict(id='A', kind='UGV', team='blue', position=[0, 0, 1], inventory={'upper_missile': 2}),
                              dict(id='B', kind='UGV', team='red', position=[20, 0, 1])])
        s.submit(dict(id='one', attacker='A', target='B', weapon='upper_missile', source='manual'))
        report = dict(s.snapshot(), config=s.config, ready_at=s.ready_at, contacts={'A': ['B']})
        with TemporaryDirectory() as d:
            path = Path(d)
            (path/'.live_attack_geometry.json').write_text(json.dumps(dict(obstacles=[], info={})), encoding='utf-8')
            p = inspection(path, report, 'A', 'B', 'upper_missile')
            self.assertEqual(p['reason'], 'cooldown')
            self.assertEqual(p['remaining'], 1)
            self.assertEqual(len(s.events), 1)
            self.assertEqual(viewport(path, [-10, -10, 50, 50])['obstacles'], [])

    def test_recorded_inspection_rebuild_does_not_keep_empty_map_cache(self):
        s = AttackSimulation([dict(id='A', kind='UGV', team='blue', position=[0, 0, 1], inventory={'upper_missile': 2}),
                              dict(id='B', kind='UGV', team='red', position=[20, 0, 1])])
        report = dict(s.snapshot(), config=s.config, ready_at={}, contacts={'A': []})
        with TemporaryDirectory() as d:
            path = Path(d)
            (path/'.live_attack_geometry.json').write_text(json.dumps(dict(obstacles=[
                dict(id='wall', bounds=[5, -2, 10, 2], height_m=10)], info={})), encoding='utf-8')
            result = inspection(path, report, 'A', 'B', 'upper_missile')
            self.assertFalse(result['eligible'])
            self.assertEqual(result['blocker']['id'], 'wall')

    def test_lost_view_cannot_inspect_hidden_current_position(self):
        s = AttackSimulation([dict(id='A', kind='UGV', team='blue', position=[0, 0, 1]),
                              dict(id='B', kind='UGV', team='red', position=[20, 0, 1])])
        s.set_position('B', [400, 0, 1])
        report = dict(s.snapshot(), config=s.config, contacts={'A': []},
                      observations=[dict(observer=a, target=b, **r) for (a, b), r in s.observations.items()])
        with TemporaryDirectory() as d:
            result = inspection(Path(d), report, 'A', 'B', 'upper_missile', mode='platform')
            self.assertEqual(result['reason'], 'not_visible')
            self.assertNotIn('distance_m', result)
        self.assertEqual(next(e for e in recorded_view(report, 'platform', observer='A') if e['id']=='B')['position'], [20, 0, 1])


if __name__ == '__main__':
    unittest.main()
