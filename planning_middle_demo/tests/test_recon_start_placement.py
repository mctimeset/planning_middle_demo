"""Generated recon stations must be clear and reachable before dispatch."""
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tests.test_interop import formation, message, point_task
from interop.geometry import point_in_polygon
from interop.message import parse_message
from interop.scheduler import Planner
from workbench_patrol_editor import preview_task
from workbench_recon_starts import ReconStartSpace, prepare_recon_starts


def inputs(*, generated=False):
    units = formation()
    units['formation']['units'][0]['position'] = [-40,0]
    for index in range(2):
        unit = deepcopy(units['formation']['units'][1])
        unit.update(unit_id='Q%d'%index, robot_id=52+index, position=[-35,10+10*index])
        units['formation']['units'].append(unit)
    task = point_task(task_type='T-RCN', required_capabilities={'RCN':1}, min_units=4, max_units=4,
        target={'area':[[-50,-40],[50,-40],[50,40],[-50,40]]},
        params=dict(search_points=[[15,0],[-20,25],[30,25],[-20,-25]], duration_s=20,
                    platform_mix={'mode':'quota','classes':['UGV','QUAV'],'counts':{'UGV':1,'QUAV':3}},
                    _workbench_task=True))
    if generated:
        task['params']['_auto_search_points'] = deepcopy(task['params']['search_points'])
    units['meta'].update(scene_bounds=[-60,-60,60,60], grid_bounds_m=[-60,-60,60,60])
    return message(tasks=[task]), units


class ReconStartPlacementTests(unittest.TestCase):
    def resized_inputs(self, count, *, generated=True):
        msg, units = inputs(generated=generated)
        extra = deepcopy(units['formation']['units'][-1])
        extra.update(unit_id='Q-extra', robot_id=54, position=[-35, 40])
        units['formation']['units'].append(extra)
        task = msg['tasks'][0]
        task.update(min_units=count, max_units=count)
        task['params']['platform_mix']['counts']['QUAV'] = count-1
        return msg, units

    def test_automatic_stations_follow_increased_and_reduced_crew_counts(self):
        for count in (5, 3):
            with self.subTest(count=count):
                msg, units = self.resized_inputs(count)
                before = deepcopy(msg)
                fixed = prepare_recon_starts(msg, units, 'source')
                params = fixed['tasks'][0]['params']
                self.assertEqual(len(params['search_points']), count)
                self.assertEqual(params['search_points'], params['_auto_search_points'])
                self.assertEqual(fixed['tasks'][0]['target'], msg['tasks'][0]['target'])
                self.assertEqual(params['platform_mix'], msg['tasks'][0]['params']['platform_mix'])
                self.assertEqual(msg, before)
                plan = Planner(parse_message(fixed, units)).plan()
                self.assertFalse(plan.unassigned)
                self.assertEqual(len(plan.assignments), count)

    def test_preview_resizes_automatic_stations_before_decomposing(self):
        msg, units = self.resized_inputs(5)
        result = preview_task(dict(message=msg, formation=units, task_id='T1', now=0))
        self.assertFalse(result['error'])
        self.assertEqual(len(result['slots']), 5)
        self.assertEqual(len(result['geometry_params']['search_points']), 5)

    def test_count_mismatch_does_not_rewrite_manual_or_stale_stations(self):
        for mode in ('unmarked', 'explicit_manual', 'stale_auto'):
            with self.subTest(mode=mode):
                msg, units = self.resized_inputs(5, generated=mode != 'unmarked')
                params = msg['tasks'][0]['params']
                if mode == 'explicit_manual':
                    params['_manual_search_points'] = True
                if mode == 'stale_auto':
                    params['_auto_search_points'][0] = [0, 0]
                before = deepcopy(msg)
                with self.assertRaisesRegex(ValueError, '侦察起点数须与最少平台数一致'):
                    prepare_recon_starts(msg, units, 'source')
                self.assertEqual(msg, before)

    def test_explicit_repair_can_resize_manual_stations(self):
        msg, units = self.resized_inputs(5, generated=False)
        msg['tasks'][0]['params']['_manual_search_points'] = True
        before = deepcopy(msg)
        result = preview_task(dict(message=msg, formation=units, task_id='T1', now=0,
                                   repair_recon_starts=True))
        self.assertFalse(result['error'])
        self.assertEqual(len(result['slots']), 5)
        self.assertEqual(len(result['geometry_params']['search_points']), 5)
        self.assertEqual(msg, before)

    def test_generated_start_is_repaired_and_all_four_seats_are_assignable(self):
        msg, units = inputs(generated=True)
        original = deepcopy(msg)
        fixed = prepare_recon_starts(msg, units, 'source')
        self.assertEqual(msg, original)
        before, after = msg['tasks'][0], fixed['tasks'][0]
        self.assertEqual(after['target'], before['target'])
        self.assertEqual(after['params']['platform_mix'], before['params']['platform_mix'])
        self.assertNotEqual(after['params']['search_points'][0], [15,0])
        self.assertEqual(after['params']['search_points'][1:], before['params']['search_points'][1:])
        self.assertTrue(after['params']['_recon_start_adjustments'])
        scene = parse_message(fixed, units)
        ReconStartSpace(scene.tasks[0], scene).validate()
        plan = Planner(scene).plan()
        self.assertEqual(len(plan.assignments),4)
        self.assertFalse(plan.unassigned)

    def test_authored_start_inside_building_is_rejected_without_rewriting_it(self):
        msg, units = inputs()
        before = deepcopy(msg)
        with self.assertRaisesRegex(ValueError, '侦察起点 1.*UGV.*建筑'):
            prepare_recon_starts(msg, units, 'source')
        self.assertEqual(msg,before)

    def test_stale_auto_marker_does_not_override_a_manual_edit(self):
        msg, units = inputs(generated=True)
        msg['tasks'][0]['params']['_auto_search_points'][0] = [0,0]
        with self.assertRaisesRegex(ValueError, '侦察起点 1'):
            prepare_recon_starts(msg,units,'source')

    def test_clear_but_disconnected_ground_station_is_repaired(self):
        msg, units = inputs(generated=True)
        units['constraints'] = [dict(constraint_id='WALL',type='no_go',
            area={'polygon':[[-3,-65],[3,-65],[3,65],[-3,65]]})]
        points = [[30,0],[-20,25],[30,25],[-20,-25]]
        msg['tasks'][0]['params'].update(search_points=points, _auto_search_points=deepcopy(points))
        scene = parse_message(msg, units)
        with self.assertRaisesRegex(ValueError, '无法.*到达'):
            ReconStartSpace(scene.tasks[0],scene).validate()
        fixed = prepare_recon_starts(msg,units,'source')
        self.assertLess(fixed['tasks'][0]['params']['search_points'][0][0], -3)
        scene = parse_message(fixed,units)
        ReconStartSpace(scene.tasks[0],scene).validate()

    def test_full_map_fast_preview_checks_real_obstacles_first(self):
        msg, units = inputs()
        units['meta'].update(map_id='overture_full',map_scene_bounds=[-60,-60,60,60])
        result = preview_task(dict(message=msg,formation=units,task_id='T1',now=0))
        self.assertIn('侦察起点 1', result['error'])
        self.assertIn('建筑',result['error'])
        self.assertFalse(result['slots'])

    def test_explicit_repair_preview_returns_reviewable_new_stations(self):
        msg, units = inputs()
        before = deepcopy(msg)
        result = preview_task(dict(message=msg,formation=units,task_id='T1',now=0,repair_recon_starts=True))
        self.assertFalse(result['error'])
        self.assertEqual(len(result['slots']),4)
        self.assertNotEqual(result['geometry_params']['search_points'][0],[15,0])
        self.assertEqual(msg,before)

    def test_invalid_authored_station_is_rejected_before_creating_run(self):
        import workbench_server as backend
        msg, units = inputs()
        geometry = dict(bounds=[-60,-60,60,60],obstacles=[
            dict(id='BLOCK',polygon=[[10,-5],[20,-5],[20,5],[10,5]])])
        with tempfile.TemporaryDirectory() as temp, patch.object(backend,'OUTPUTS',Path(temp)), \
                patch('interop.urban_maps._map_items',return_value=geometry), \
                patch('interop.urban_maps.load_map',return_value={'runtime':{}}):
            with self.assertRaisesRegex(ValueError, '侦察起点 1'):
                backend.Workbench().start(dict(scenario='interop_recon',planner='interop',map_id='overture_full',
                    edit=dict(tasks=msg['tasks'],units=units['formation']['units'])))
            self.assertEqual(list(Path(temp).iterdir()),[])

    def test_no_clear_station_reports_failure_instead_of_returning_blocked_point(self):
        msg, units = inputs(generated=True)
        units['constraints']=[dict(constraint_id='SOLID',type='no_go',
            area={'polygon':[[-55,-55],[55,-55],[55,55],[-55,55]]})]
        with self.assertRaisesRegex(ValueError, '未找到.*替代点'):
            prepare_recon_starts(msg,units,'source')


if __name__ == '__main__':
    unittest.main()
