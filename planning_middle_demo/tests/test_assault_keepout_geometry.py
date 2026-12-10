# -*- coding: utf-8 -*-
"""目标禁入几何与 objective_radius 解耦：点目标半径 / 面目标多边形+余量。"""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from behaviors import AssaultBehavior
from city_nav import NavMap, distance
from interop.model import Scenario, Task
from interop.runtime import _asl_job


CENTER = [0.0, 0.0]


def _behavior(staging, objectives=None, **params):
    nav = NavMap((-400, -400, 400, 400), [])
    pids = list(staging)
    behavior = AssaultBehavior(
        dict(job_id='ASL-KEEPOUT', type='assault', pos=CENTER), nav, pids,
        dict(staging_center=CENTER, staging_radius=60.0,
             objective_radius=20.0, arrive_tol=0.8,
             staging_by_pid=staging, objective_by_pid=objectives,
             scout_pid=None, assessor_pid=None, **params))
    behavior.set_platform_caps({
        pid: dict(kind='TANK', can_climb=False) for pid in pids})
    behavior.speeds = {pid: 10.0 for pid in pids}
    return behavior


class AssaultKeepoutGeometryTests(unittest.TestCase):
    def test_default_point_target_uses_authored_objective_radius(self):
        behavior = _behavior({'t1': [0.0, 90.0]})
        geometry = behavior.metrics['assault_approach']['keepout_geometry']
        self.assertEqual(geometry['type'], 'point')
        self.assertEqual(geometry['radius_m'], 20.0)
        self.assertEqual(geometry['source'],
                         'point_target_conservative_objective_radius')
        self.assertNotAlmostEqual(geometry['radius_m'], 0.8 * 20.0, places=3)

    def test_explicit_point_radius_overrides_objective_radius(self):
        behavior = _behavior({'t1': [0.0, 90.0]}, target_radius_m=8.0)
        geometry = behavior.metrics['assault_approach']['keepout_geometry']
        self.assertEqual(geometry['radius_m'], 8.0)
        self.assertEqual(geometry['source'], 'target_radius_m')

    def test_legacy_radius_field_still_supported(self):
        behavior = _behavior({'t1': [0.0, 90.0]},
                             target_keepout_radius_m=6.0)
        geometry = behavior.metrics['assault_approach']['keepout_geometry']
        self.assertEqual(geometry['radius_m'], 6.0)
        self.assertEqual(geometry['source'],
                         'target_keepout_radius_m_legacy')

    def test_area_target_polygon_and_margin_flag_crossing(self):
        polygon = [[-10.0, -10.0], [10.0, -10.0],
                   [10.0, 10.0], [-10.0, 10.0]]
        behavior = _behavior(
            {'t1': [0.0, 90.0]},
            objectives={'t1': [0.0, -30.0]},
            target_geometry='area', target_keepout_polygon=polygon,
            target_keepout_margin_m=5.0)
        audit = behavior.metrics['assault_approach']
        geometry = audit['keepout_geometry']
        self.assertEqual(geometry['type'], 'polygon')
        self.assertEqual(geometry['margin_m'], 5.0)
        self.assertEqual(len(geometry['polygon']), 4)
        row = audit['members']['t1']
        self.assertTrue(row['crosses_keepout'],
                        '穿过面目标多边形的进入路线必须被识别')
        self.assertEqual(row['keepout_type'], 'polygon')

    def test_margin_alone_marks_near_edge_route(self):
        polygon = [[-10.0, -10.0], [10.0, -10.0],
                   [10.0, 10.0], [-10.0, 10.0]]
        behavior = _behavior(
            {'t1': [0.0, 90.0]},
            objectives={'t1': [14.0, -40.0]},
            target_geometry='area', target_keepout_polygon=polygon,
            target_keepout_margin_m=6.0)
        row = behavior.metrics['assault_approach']['members']['t1']
        self.assertTrue(row['crosses_keepout'],
                        '距多边形边缘小于余量的路线应判为禁入')

    def test_area_without_polygon_falls_back_to_point_with_audit(self):
        behavior = _behavior({'t1': [0.0, 90.0]}, target_geometry='area')
        geometry = behavior.metrics['assault_approach']['keepout_geometry']
        self.assertEqual(geometry['type'], 'point')
        self.assertEqual(geometry['source'],
                         'area_without_polygon_point_fallback')

    def test_point_detour_keeps_minimum_clearance(self):
        behavior = _behavior(
            {'t1': [0.0, 90.0]},
            objectives={'t1': [0.0, -30.0]},
            target_radius_m=10.0)
        path = [[0.0, 90.0], [0.0, -30.0]]
        rerouted = behavior._keepout_route('t1', path)
        self.assertIsNotNone(rerouted)
        self.assertGreater(len(rerouted), 2)
        clearance = min(distance(tuple(CENTER), tuple(point))
                        for point in rerouted)
        self.assertGreaterEqual(clearance, 10.0 - 1e-6)
        detour = behavior.metrics['assault_keepout_detours']['t1']
        self.assertGreaterEqual(detour['detour_radius_m'], 10.0)

    def test_runtime_view_passes_keepout_geometry_to_behavior(self):
        polygon = [[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]]
        task = Task(
            task_id='ASL-PASS', task_type='T-ASL', priority=1,
            target={'point': [0.0, 0.0]},
            required_capabilities={'ASL': 1},
            min_units=2, max_units=2,
            window_start_s=0.0, window_end_s=100.0,
            params=dict(
                target_geometry='area',
                target_keepout_polygon=polygon,
                target_keepout_margin_m=3.0,
                target_radius_m=7.0))
        scenario = Scenario('PASS', [], [task],
                            meta={'ground_road_mode': 'free'})
        behavior = _asl_job(task, scenario)['_behavior']
        self.assertEqual(behavior['target_geometry'], 'area')
        self.assertEqual(behavior['target_keepout_polygon'], polygon)
        self.assertEqual(behavior['target_keepout_margin_m'], 3.0)
        self.assertEqual(behavior['target_radius_m'], 7.0)


if __name__ == '__main__':
    unittest.main()
