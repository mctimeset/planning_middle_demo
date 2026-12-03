"""Editor destinations and worker validation must agree without rewriting inputs."""
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from tests.test_interop import formation, message, point_task
from interop.demo_defaults import TASK_FLEETS, recon_search_points
from interop.geometry import point_in_polygon
from interop.message import parse_message
from interop.random_tasks import _prepare_obstacles
from interop.templates import recon_start_points
from workbench_patrol_editor import (check_initial_geometry, task_geometry_error,
                                    _obstacles, _fit_recon_points, preview_task)
from workbench_task_editor import editor_task_types


class EditorConfigConsistencyTests(unittest.TestCase):
    def test_behavior_progress_uses_its_own_job_identity(self):
        from mock_fleet import MockFleet
        fleet = MockFleet(slow_once={'T2': 0.5})
        for task_id, expected in [('T1', 4.0), ('T2', 2.0)]:
            behavior = SimpleNamespace(phase='search', params={}, progress_frac=lambda: 0.4)
            runner = SimpleNamespace(behavior=behavior, agents={}, enforce_profiles=False,
                                     samples=[], routes=[], events=[], time=1.0,
                                     step=lambda record: False)
            job = dict(bh_runner=runner, bh_job={'job_id': task_id}, members={}, work=10.0)
            self.assertFalse(fleet._step_behavior(job, 1, []))
            self.assertEqual(job['progress'], expected)
            behavior.progress_frac = lambda: 0.1
            fleet._step_behavior(job, 2, [])
            self.assertEqual(job['progress'], expected)

    def test_catalog_counts_follow_current_quota(self):
        for kind, item in editor_task_types().items():
            count=sum(TASK_FLEETS[kind].values())
            self.assertEqual(item['defaults']['min_units'], count)
            self.assertEqual(item['demo']['min_units'], count)
            if kind == 'T-RCN':
                self.assertEqual(len(item['demo']['params']['search_points']), count)

    def test_generated_starts_handle_non_square_counts_and_concave_area(self):
        area = [[0, 0], [100, 0], [100, 25], [25, 25], [25, 100], [0, 100]]
        for count in (1, 3, 12, 15, 16, 21):
            points = recon_search_points(area, count)
            self.assertEqual(len(points), count)
            self.assertEqual(len(set(map(tuple, points))), count)
            self.assertTrue(all(point_in_polygon(p, area) for p in points))

    def recon_scene(self, start):
        task = point_task(task_type='T-RCN', target={'area': [[-50,-50],[50,-50],[50,50],[-50,50]]},
                          params={'search_points': [start], 'duration_s': 20})
        return parse_message(message(tasks=[task]), formation())

    def test_recommended_starts_require_clearance_while_saved_geometry_is_allowed(self):
        scene = self.recon_scene([0, 0])
        self.assertEqual(task_geometry_error(scene.tasks[0], scene, _obstacles(scene)), '')
        for point in ([15, 0], [9.5, 0]):
            blocked = self.recon_scene(point)
            self.assertTrue(task_geometry_error(blocked.tasks[0], blocked, _obstacles(blocked), check_obstacles=True))
            self.assertEqual(task_geometry_error(blocked.tasks[0], blocked, _obstacles(blocked)),'')

    def test_recommendation_moves_derived_start_without_mutating_original(self):
        scene = self.recon_scene([15, 0])
        scene.meta['scene_bounds'] = [-100, -100, 100, 100]
        scene.tasks[0].params['platform_mix'] = {'mode':'quota','classes':['UGV'],'min_each':1}
        before = deepcopy(scene.tasks[0])
        zones = _prepare_obstacles([polygon for _, polygon in _obstacles(scene)])
        fitted, changed = _fit_recon_points(scene.tasks[0], scene, zones)
        self.assertEqual(scene.tasks[0], before)
        self.assertNotEqual(changed['search_points'], [[15, 0]])
        self.assertEqual(task_geometry_error(fitted, scene, _obstacles(scene)), '')

    def test_selected_map_rejects_blocked_concrete_recon_start_without_moving_input(self):
        scene = self.recon_scene([9.5, 0])
        scene.constraints.clear()
        before = deepcopy(scene)
        geometry = {'bounds': [-100,-100,100,100], 'obstacles':[
            {'id':'real-building','polygon': [[10,-5],[20,-5],[20,5],[10,5]]}]}
        with patch('interop.urban_maps._map_items', return_value=geometry):
            with self.assertRaisesRegex(ValueError, '侦察起点 1.*净空'):
                check_initial_geometry(scene, 'overture_full')
        self.assertEqual(scene, before)

    def test_manual_start_count_is_not_silently_repaired(self):
        scene = self.recon_scene([0, 0])
        task = replace(scene.tasks[0], min_units=2, max_units=2)
        with self.assertRaisesRegex(ValueError, '起点数须与最少平台数一致'):
            recon_start_points(task)

    def test_invalid_edit_does_not_create_a_failed_run(self):
        import workbench_server as backend
        task = point_task(target={'point': [150, 0]})
        edit = dict(tasks=[task], units=formation()['formation']['units'])
        geometry = {'bounds': [-100,-100,100,100], 'obstacles':[
            {'id':'building','polygon': [[10,-5],[20,-5],[20,5],[10,5]]}]}
        with tempfile.TemporaryDirectory() as temp, \
                patch.object(backend, 'OUTPUTS', Path(temp)), \
                patch('interop.urban_maps._map_items', return_value=geometry):
            with self.assertRaisesRegex(ValueError, '地图运行区'):
                backend.Workbench().start(dict(scenario='interop_recon', planner='interop',
                                              map_id='overture_full', edit=edit))
            self.assertEqual(list(Path(temp).iterdir()), [])

    def test_full_map_preview_discloses_route_limit_and_preserves_meta(self):
        units = formation(constraints=[])
        units['meta'].update(map_id='overture_full', map_scene_bounds=[-100,-100,100,100])
        before = deepcopy(units)
        result = preview_task(dict(message=message(tasks=[point_task()]), formation=units,
                                   task_id='T1', now=0, max_ticks=200))
        self.assertFalse(result['route_checked'])
        self.assertIn('后台规划', result['validation_note'])
        self.assertEqual(units, before)


if __name__ == '__main__':
    unittest.main()
