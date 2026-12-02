"""SDF mesh maps must agree across conversion, planning, editing and playback."""
from copy import deepcopy
import gzip
import importlib.util
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import workbench_server as server
from desktop_workflow import validate_draft
from interop.geometry import point_in_polygon, segment_intersects_polygon
from interop.mesh_maps import validate_positions
from interop.message import parse_message
from interop.runtime import nav_from_scenario
from interop.urban_maps import (MAP_ROOT, _map_items, apply_map_to_formation,
                                load_map, map_catalog, scene_geometry)
from behaviors import make_behavior

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('convert_sdf_map', ROOT/'tools/convert_sdf_map.py')
converter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(converter)


class MeshMapTests(unittest.TestCase):
    def inputs(self):
        return server.interop_inputs_for('interop_overture_navigation')

    def mapped(self):
        message, formation = self.inputs()
        formation, geometry = apply_map_to_formation(formation, 'overture_local')
        return message, formation, geometry

    def test_courtyard_remains_empty_in_occupied_polygons(self):
        vertices = [[x,y,0] for x,y in [(0,0),(10,0),(10,10),(0,10),
                                       (3,3),(7,3),(7,7),(3,7)]]
        faces = [[0,1,5],[0,5,4],[1,2,6],[1,6,5],
                 [2,3,7],[2,7,6],[3,0,4],[3,4,7]]
        polygons, holes, area = converter.footprint(vertices, faces)
        self.assertEqual(holes, 1)
        self.assertEqual(area, 84)
        self.assertFalse(any(point_in_polygon([5,5], p) for p in polygons))
        self.assertTrue(any(point_in_polygon([1,5], p) for p in polygons))

    def test_simple_concave_boundary_is_not_replaced_with_box(self):
        vertices = [[x,y,0] for x,y in [(0,0),(4,0),(4,1),(1,1),(1,4),(0,4)]]
        faces = [[0,1,2],[0,2,3],[0,3,4],[0,4,5]]
        polygons, holes, area = converter.footprint(vertices, faces)
        self.assertEqual(len(polygons), 1)
        self.assertEqual(area, 7)
        self.assertFalse(point_in_polygon([3,3],polygons[0]))

    def test_full_export_and_local_selection_are_consistent(self):
        directory = MAP_ROOT/'overture_local'
        full = json.loads(gzip.decompress((directory/'full_map.json.gz').read_bytes()))
        local = load_map('overture_local')
        self.assertEqual(len({b['building_id'] for b in full['buildings']}), 18477)
        for key in ('buildings','roads','parks','obstacles'):
            expected = [b for b in full[key] if converter.intersects(b['polygon'],local['bounds'])]
            self.assertEqual(local[key],expected,key)
        self.assertEqual(local['bounds'],[-250,-250,250,250])
        self.assertEqual(len(local['buildings']),178)

    def test_visible_obstacles_exactly_match_planner_constraints(self):
        message, formation, geometry = self.mapped()
        self.assertEqual([c['area']['polygon'] for c in formation['constraints']],
                         [b['polygon'] for b in geometry['obstacles']])
        self.assertTrue(all(c['applies_to']=='ground' for c in formation['constraints'][178:]))
        self.assertEqual(geometry['scale'],1)
        self.assertFalse(any('map_ground' in c['constraint_id'] for c in formation['constraints']))
        self.assertIn('overture_local',[m['id'] for m in map_catalog()])
        validate_positions(parse_message(message,formation))

    def test_snapshot_does_not_read_changed_or_missing_installed_map(self):
        _, formation, geometry = self.mapped()
        with patch('interop.urban_maps.load_map',side_effect=OSError('map replaced')):
            saved = scene_geometry(formation['meta'])
        self.assertEqual(saved['obstacles'],geometry['obstacles'])
        saved['obstacles'].clear()
        self.assertTrue(formation['meta']['map_geometry_snapshot']['obstacles'])
        formation['meta']['map_geometry_snapshot']['obstacles'].clear()
        with self.assertRaisesRegex(ValueError,'快照校验失败'):
            scene_geometry(formation['meta'])

    def test_illegal_unit_and_task_positions_are_rejected_before_running(self):
        message, formation, geometry = self.mapped()
        polygon = next(b['polygon'] for b in geometry['buildings']
                       if all(-240 < p[0] < 240 and -240 < p[1] < 240 for p in b['polygon']))
        # An actual vertex is occupied even for an irregular footprint.
        point = polygon[0]
        invalid = deepcopy(formation)
        invalid['formation']['units'][0]['position'] = dict(x=point[0],y=point[1])
        with self.assertRaisesRegex(ValueError,'障碍|净空'):
            validate_positions(parse_message(message,invalid))
        invalid = deepcopy(message)
        invalid['tasks'][0]['target']={'point':[300,0]}
        with self.assertRaisesRegex(ValueError,'地图运行区'):
            validate_draft(server,dict(request={'scenario':'interop_overture_navigation', 'map_id':'overture_local'},
                                       message=invalid,formation=formation))

    def test_legacy_switch_deploys_distinct_clear_points_and_reapply_does_not_move(self):
        _, formation = self.inputs()
        formation['meta'].pop('map_id')
        formation, geometry = apply_map_to_formation(formation,'overture_local')
        message, _ = self.inputs()
        validate_positions(parse_message(message,formation), tasks=False)
        positions = [u['position'] for u in formation['formation']['units']]
        self.assertEqual(len({json.dumps(p,sort_keys=True) for p in positions}),len(positions))
        repeated, _ = apply_map_to_formation(formation,'overture_local')
        self.assertEqual(positions,[u['position'] for u in repeated['formation']['units']])

    def test_switching_back_to_a_legacy_map_removes_mesh_snapshot(self):
        _, formation, _ = self.mapped()
        switched, geometry = apply_map_to_formation(formation,'residential')
        self.assertNotIn('map_geometry_snapshot',switched['meta'])
        self.assertEqual(scene_geometry(switched['meta'])['obstacles'],geometry['obstacles'])

    def test_all_five_task_types_use_the_current_map_by_default(self):
        for scenario in ('interop_containment', 'interop_hold',
                         'interop_patrol', 'interop_recon', 'interop_asl'):
            with self.subTest(scenario=scenario):
                self.assertEqual(
                    server.validate_config({'scenario': scenario})['map_id'],
                    'overture_full',
                )
                message, formation = server.interop_inputs_for(scenario)
                draft, summary = validate_draft(server, dict(
                    request=dict(
                        scenario=scenario,
                        # Validate the current full-map default. The 500 m crop
                        # cannot hold the current 50-platform deployment plus
                        # a separate 16-member task footprint.
                        map_id='overture_full',
                        randomize_tasks=True,
                        task_seed=12345,
                        reseed_on_run=False,
                    ),
                    message=message,
                    formation=formation,
                ))
                self.assertEqual(summary['map']['id'], 'overture_full')
                self.assertEqual(summary['map']['buildings'],
                                 len(load_map('overture_full')['buildings']))
                self.assertEqual(summary['platforms'], 50)
                self.assertEqual(
                    draft['message']['_meta']['task_placement']['map_id'],
                    'overture_full',
                )
                validate_positions(parse_message(
                    draft['message'], draft['formation']))

    def test_low_air_patrol_detours_while_high_aircraft_overflies(self):
        message, formation, _ = self.mapped()
        scene = parse_message(message, formation)
        nav = nav_from_scenario(scene, avoid_threats=False)
        area = [[-96.027, -11.846], [-34.027, -11.846],
                [-34.027, 50.154], [-96.027, 50.154]]
        job = dict(
            job_id='AIR-PATROL', type='patrol', pos=[-65.0, 19.0],
            _behavior=dict(
                waypoints=area, cycles=1,
                air_altitude={'low': 6.0, 'high': 25.0},
                air_patrol_speed_mps=3.0,
            ),
        )
        behavior = make_behavior(job, nav, ['low', 'high'])
        behavior.speeds = {'low': 6.0, 'high': 6.0}
        behavior.set_platform_caps({
            'low': dict(kind='PLANE', can_climb=True, start_z=6.0),
            'high': dict(kind='PLANE', can_climb=True, start_z=25.0),
        })
        router = nav.route_router
        low_obstacles = router.obstacles_for(True, 6.0)
        high_obstacles = router.obstacles_for(True, 25.0)
        for pid, obstacles in (('low', low_obstacles),
                               ('high', high_obstacles)):
            route = behavior.air_routes[pid]
            self.assertGreater(len(route), 4)
            for start, end in zip(route, route[1:] + route[:1]):
                self.assertFalse(any(
                    segment_intersects_polygon(start, end, polygon)
                    for polygon in obstacles), (pid, start, end))
        building = next(
            item for item in scene.constraints
            if item.get('height_m') == 12.0
            and point_in_polygon([-53.0, 30.0], item['area']['polygon']))
        self.assertTrue(any(
            segment_intersects_polygon(start, end, building['area']['polygon'])
            for start, end in zip(behavior.air_routes['high'],
                                  behavior.air_routes['high'][1:]
                                  + behavior.air_routes['high'][:1])))
        self.assertFalse(any(
            segment_intersects_polygon(start, end, building['area']['polygon'])
            for start, end in zip(behavior.air_routes['low'],
                                  behavior.air_routes['low'][1:]
                                  + behavior.air_routes['low'][:1])))

    def test_periodic_plan_cache_releases_dependent_work(self):
        from tests.test_interop import message, formation, point_task
        from interop.runtime import InteropPlanner, to_v2_dict
        from run_demo_v2 import simulate
        msg = message(tasks=[point_task(task_id='A',target={'point':[5,0]},params={'duration_s':2}),
                             point_task(task_id='B',target={'point':[8,0]},params={'duration_s':2},depends_on=['A'])])
        frm = formation(constraints=[])
        frm['formation']['units']=frm['formation']['units'][:1]
        frm['meta'].update(reuse_stable_plan=True,runtime_replan_period_s=2)
        parsed=parse_message(msg,frm)
        data=to_v2_dict(parsed,msg,frm)
        report,audit=simulate(data,planner=InteropPlanner(parsed,data=data),motion='real',
                              behavior=False,max_ticks=100)
        self.assertTrue(report['all_succeeded'],report['jobs'])
        self.assertTrue(any(r['kind']=='job_dispatched' and r['job_id']=='B' for r in audit))


if __name__=='__main__':
    unittest.main()
