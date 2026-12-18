"""Crew edits must keep derived patrol stations clear and shared with runtime."""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

from interop.message import parse_message
from interop.runtime import InteropPlanner, to_v2_dict
from interop.scheduler import Planner
from interop.errors import PlanningError
from interop.templates import decompose, patrol_layout_key, patrol_loop
from run_demo_v2 import simulate
from tests.test_subtask_reassignment import _formation, _message, _ugv
from workbench_live import LiveRun, check_changed_tasks
from workbench_patrol_starts import prepare_patrol_starts


def inputs(count=5):
    message = _message(end_s=1000)
    message['tasks'][0].update(task_type='T-PTL', required_capabilities={'PTL': 1},
        target={'patrol_area': [[0, 0], [100, 0], [100, 100], [0, 100]]},
        min_units=count, max_units=count, params=dict(duration_s=20, cycles=1,
            follow_boundary=True, patrol_lane_inset_m=12, _workbench_task=True,
            platform_mix=dict(mode='quota', classes=['UGV'], counts={'UGV': count})))
    formation = _formation([_ugv(i, x=-30, y=15*i) for i in range(1, 7)])
    formation['meta'].update(grid_bounds_m=[-100, -100, 400, 400],
                             grid_cell_m=1, enforce_platform_profiles=True)
    formation['constraints'] = [dict(type='no_go', applies_to='all', height_m=20,
        area=dict(polygon=[[35, 7], [45, 7], [45, 17], [35, 17]]))]
    return message, formation


class PatrolStartPlacementTests(unittest.TestCase):
    def test_turn_clearance_stations_connect_to_the_physical_planning_grid(self):
        from interop.routing import Router
        message, formation = inputs(4)
        formation['meta'].update(ground_turn_clearance=True, grid_cell_m=3)
        fixed = prepare_patrol_starts(message, formation, 'source')
        scene = parse_message(fixed, formation)
        grid = Router(scene, []).profile_router('UGV')
        self.assertTrue(all(grid.point_free(point) for point in patrol_loop(scene.tasks[0])[1]))
        self.assertEqual(fixed['tasks'][0]['target'], message['tasks'][0]['target'])

    def test_blocked_derived_station_is_repaired_and_runtime_uses_same_loop(self):
        message, formation = inputs()
        original = deepcopy((message, formation))
        scene = parse_message(message, formation)
        decompose(scene)
        self.assertIn('T1-S1', scene.meta['task_access_points'])
        fixed = prepare_patrol_starts(message, formation, 'source')
        scene = parse_message(fixed, formation)
        check_changed_tasks(scene, decompose(scene), {'T1'}, set(), 0, 'timeliness')
        plan = Planner(scene).plan()
        self.assertFalse(plan.unassigned)
        self.assertEqual(len({a.unit_id for a in plan.assignments}), 5)
        loop = patrol_loop(scene.tasks[0])[1]
        self.assertNotEqual(tuple(loop[0]), (40, 12))
        runtime = to_v2_dict(scene, fixed, formation)
        self.assertEqual([tuple(point) for point in loop],
                         [tuple(point) for point in runtime['jobs'][0]['_behavior']['waypoints']])
        self.assertEqual(fixed['tasks'][0]['target'], message['tasks'][0]['target'])
        self.assertEqual((message, formation), original)

    def test_repeated_crew_edits_rebuild_stale_derived_stations(self):
        message, formation = inputs(3)
        for count in (3, 4, 5, 3, 6):
            with self.subTest(count=count):
                task = message['tasks'][0]
                task.update(min_units=count, max_units=count)
                task['params']['platform_mix']['counts']['UGV'] = count
                message = prepare_patrol_starts(message, formation, 'source')
                scene = parse_message(message, formation)
                self.assertEqual(len(patrol_loop(scene.tasks[0])[1]), max(4, count))
                plan = Planner(scene).plan()
                self.assertEqual(len(plan.assignments), count)
                self.assertFalse(plan.unassigned)

    def test_authored_checkpoints_are_not_silently_relocated(self):
        message, formation = inputs(3)
        message['tasks'][0]['params'].update(follow_boundary=False,
            checkpoints=[[40, 12], [88, 20], [80, 88]])
        before = deepcopy(message)
        fixed = prepare_patrol_starts(message, formation, 'source')
        self.assertEqual(fixed, before)
        scene = parse_message(fixed, formation)
        decompose(scene)
        self.assertIn('T1-S1', scene.meta['task_access_points'])

    def test_untouched_clear_patrol_is_not_changed_by_preparation(self):
        message, formation = inputs(3)
        formation['constraints'] = []
        self.assertEqual(prepare_patrol_starts(message, formation, 'source'), message)

    def test_preview_and_save_prepare_the_same_patrol_stations(self):
        from workbench_patrol_editor import preview_task
        message, formation = inputs()
        fixed = prepare_patrol_starts(message, formation, 'source')
        result = preview_task(dict(message=message, formation=formation, task_id='T1', now=0))
        self.assertFalse(result['error'])
        self.assertEqual(result['geometry_params']['_auto_patrol_checkpoints'],
                         fixed['tasks'][0]['params']['_auto_patrol_checkpoints'])

    def test_geometry_change_does_not_reuse_previous_cached_loop(self):
        message, formation = inputs()
        fixed = prepare_patrol_starts(message, formation, 'source')
        fixed['tasks'][0]['target']['patrol_area'] = [[200, 200], [300, 200], [300, 300], [200, 300]]
        scene = parse_message(fixed, formation)
        self.assertTrue(all(x >= 200 and y >= 200 for x, y in patrol_loop(scene.tasks[0])[1]))

    def test_repaired_boundary_patrol_can_be_prepared_again_and_exported(self):
        message, formation = inputs(4)
        task = message['tasks'][0]
        task['task_id'] = 'BENCH-PTL'
        task['params'].pop('patrol_lane_inset_m')
        formation['constraints'][0]['area']['polygon'] = [
            [-3, -3], [3, -3], [3, 3], [-3, 3]]
        fixed = prepare_patrol_starts(message, formation, 'source')
        scene = parse_message(fixed, formation)
        loop = patrol_loop(scene.tasks[0])[1]
        self.assertNotEqual(loop[0], (0, 0))
        self.assertEqual(loop[1:], [(100, 0), (100, 100), (0, 100)])
        self.assertEqual(prepare_patrol_starts(fixed, formation, 'source'), fixed)
        runtime = to_v2_dict(scene, fixed, formation)
        self.assertEqual(loop,
                         runtime['jobs'][0]['_behavior']['waypoints'])

    def test_cached_boundary_points_accept_edges_and_vertices_in_both_windings(self):
        message, formation = inputs(8)
        task = message['tasks'][0]
        task['params'].pop('patrol_lane_inset_m')
        boundary = [[0, 0], [50, 0], [100, 0], [100, 50],
                    [100, 100], [50, 100], [0, 100], [0, 50]]
        for reverse in (False, True):
            with self.subTest(reverse=reverse):
                scene = parse_message(message, formation)
                parsed = scene.tasks[0]
                if reverse:
                    parsed.target['patrol_area'].reverse()
                parsed.params.update(_auto_patrol_layout=patrol_layout_key(parsed),
                    _auto_patrol_checkpoints=deepcopy(boundary))
                self.assertEqual(patrol_loop(parsed)[1], [tuple(p) for p in boundary])

    def test_cached_points_outside_patrol_area_are_rejected(self):
        message, formation = inputs(4)
        task = message['tasks'][0]
        task['params'].pop('patrol_lane_inset_m')
        for point in ([100.01, 50], [-0.01, 50], [50, 100.01], [50, -0.01]):
            with self.subTest(point=point):
                parsed = parse_message(message, formation).tasks[0]
                parsed.params.update(_auto_patrol_layout=patrol_layout_key(parsed),
                    _auto_patrol_checkpoints=[point, [100, 0], [100, 100], [0, 100]])
                with self.assertRaisesRegex(PlanningError, '自动起巡点须位于巡逻区内'):
                    patrol_loop(parsed)

    def test_solid_area_is_rejected_without_rewriting_the_input(self):
        message, formation = inputs()
        formation['constraints'][0]['area']['polygon'] = [[0, 0], [100, 0], [100, 100], [0, 100]]
        before = deepcopy(message)
        with self.assertRaisesRegex(ValueError, '未找到.*替代点'):
            prepare_patrol_starts(message, formation, 'source')
        self.assertEqual(message, before)

    def test_live_crew_increase_dispatches_repaired_five_member_patrol(self):
        message, formation = inputs(3)
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        with tempfile.TemporaryDirectory() as directory:
            live = LiveRun(Path(directory), data)

            def edit(core, fleet, now):
                if now == 4:
                    snapshot = live._snapshot(core, fleet, now+1)['config']
                    tasks = deepcopy(snapshot['message']['tasks'])
                    tasks[0].update(min_units=5, max_units=5)
                    tasks[0]['params']['platform_mix']['counts']['UGV'] = 5
                    live.paused, live.paused_sim_s = True, now
                    live._apply(dict(revision=0, sim_s=now, tasks=tasks,
                        units=snapshot['formation']['formation']['units']), core, fleet, now+1)
                return False if now == 8 else None

            _, audit = simulate(data, planner=InteropPlanner(parsed, data=data),
                motion='real', avoid=True, behavior=True, after_tick=edit, max_ticks=12)
        dispatched = [len(row['pids']) for row in audit if row['kind'] == 'job_dispatched']
        self.assertEqual(dispatched, [3, 5])


if __name__ == '__main__':
    unittest.main()
