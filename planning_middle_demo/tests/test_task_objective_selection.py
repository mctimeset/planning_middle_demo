"""Task directions persist independently through planning and runtime edits."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from interop.cost import CostModel, preset_for
from interop.errors import WireError
from interop.message import parse_message
from interop.runtime import nav_for_task_objective, nav_from_scenario, to_v2_dict
from interop.scheduler import Planner
import workbench_server as server
from tests.test_interop import formation, message, point_task


def mixed_message():
    return message(tasks=[point_task(task_id=tid, params={'duration_s': 8, 'objective': mode},
                                   window={'start_s': i * 70, 'end_s': 400})
                          for i, (tid, mode) in enumerate(zip(
                              ('A', 'B', 'C'), ('timeliness', 'energy', 'exposure')))])


class TaskObjectiveSelectionTests(unittest.TestCase):
    def test_each_task_uses_its_own_mapping_for_every_global_default(self):
        msg = mixed_message()
        before = deepcopy(msg)
        scene = parse_message(msg, formation(constraints=[]))
        for default in ('timeliness', 'energy', 'exposure', 'balanced'):
            model = CostModel(scene, default)
            for task in scene.tasks:
                self.assertEqual(model.row_for(task.task_id),
                                 preset_for(task.task_type, task.params['objective']))
        self.assertEqual(msg, before)

    def test_explicit_direction_overrides_saved_manual_or_global_weights(self):
        msg = mixed_message()
        msg['tasks'][1]['params']['objective_weights'] = {'time': .24, 'energy': .03, 'exposure': .03, 'ptl': .7}
        scene = parse_message(msg, formation())
        for weights in (None, (1, 0, 0)):
            self.assertEqual(CostModel(scene, 'timeliness', weights).row_for('B'),
                             preset_for('T-PTL', 'energy'))

    def test_json_roundtrip_and_change_only_one_task(self):
        from desktop_workflow import validate_draft
        draft = dict(request=dict(scenario='interop_integrated', map_id='source',
                                  objective='makespan', randomize_tasks=False, reseed_on_run=False),
                     message=mixed_message(), formation=formation(constraints=[]))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'config.json'
            saved, _ = validate_draft(server, draft, materialize_inputs=False)
            path.write_text(json.dumps(saved), encoding='utf8')
            loaded, _ = validate_draft(server, json.loads(path.read_text('utf8')),
                                       materialize_inputs=False)
        self.assertEqual(loaded['message'], saved['message'])
        old = deepcopy(loaded['message']['tasks'])
        loaded['message']['tasks'][1]['params']['objective'] = 'exposure'
        model = CostModel(parse_message(loaded['message'], loaded['formation']), 'energy')
        self.assertEqual(model.task_objectives, dict(A='timeliness', B='exposure', C='exposure'))
        self.assertEqual(loaded['message']['tasks'][0], old[0])
        self.assertEqual(loaded['message']['tasks'][2], old[2])

    def test_legacy_tasks_keep_global_default_and_aliases_are_canonical(self):
        legacy = point_task(params={'duration_s': 8})
        for goal in ('timeliness', 'energy', 'exposure'):
            scene = parse_message(message(tasks=[legacy]), formation())
            self.assertEqual(CostModel(scene, goal).row_for('T1'), preset_for('T-PTL', goal))
            self.assertNotIn('objective', legacy['params'])
        for alias, expected in (('makespan', 'timeliness'), ('dispersion', 'exposure')):
            raw = message(tasks=[point_task(params={'objective': alias})])
            self.assertEqual(parse_message(raw, formation()).tasks[0].params['objective'], expected)
            self.assertEqual(raw['tasks'][0]['params']['objective'], alias)

    def test_invalid_task_direction_is_rejected_before_planning(self):
        for value in ('unknown', 'balanced', None, 1, {}):
            with self.subTest(value=value), self.assertRaises(WireError):
                parse_message(message(tasks=[point_task(params={'objective': value})]), formation())

    def test_mixed_planner_scores_and_router_selection_are_task_local(self):
        scene = parse_message(mixed_message(), formation(constraints=[]))
        planner = Planner(scene, objective='energy')
        plan = planner.plan()
        self.assertFalse(plan.unassigned)
        self.assertEqual(plan.objective_metrics['task_objectives'],
                         dict(A='timeliness', B='energy', C='exposure'))
        for task in scene.tasks:
            record = plan.objective_metrics['task_metrics'][task.task_id]
            self.assertEqual(record['objective'], task.params['objective'])
            self.assertEqual(record['weights']['ptl'], .7)
        self.assertAlmostEqual(planner.router.risk_weight, .24)
        self.assertIn(0.0, planner._objective_routers)

    def test_task_route_matches_same_direction_with_a_different_global_default(self):
        frm = formation(constraints=[dict(constraint_id='RISK', type='threat', applies_to='ground',
            intensity=5, area={'polygon': [[8, -8], [24, -8], [24, 8], [8, 8]]})])
        frm['formation']['units'] = frm['formation']['units'][:1]
        risk_values = {}
        for mode in ('timeliness', 'energy', 'exposure'):
            raw = point_task(params={'duration_s': 8, 'objective': mode})
            actual = Planner(parse_message(message(tasks=[raw]), deepcopy(frm)), 'timeliness').plan()
            raw['params'].pop('objective')
            reference = Planner(parse_message(message(tasks=[raw]), deepcopy(frm)), mode).plan()
            self.assertTrue(actual.assignments)
            self.assertEqual(actual.assignments[0].path, reference.assignments[0].path)
            self.assertEqual(actual.objective_metrics['task_metrics']['T1']['score'],
                             reference.objective_metrics['task_metrics']['T1']['score'])
            risk_values[mode] = actual.assignments[0].risk
        self.assertLess(risk_values['exposure'], risk_values['timeliness'])

    def test_runtime_views_keep_task_direction_and_navigation_isolation(self):
        scene = parse_message(mixed_message(), formation(constraints=[]))
        view = to_v2_dict(scene, scene.message, formation(constraints=[]))
        self.assertEqual([j['_behavior']['optimization_objective'] for j in view['jobs']],
                         ['timeliness', 'energy', 'exposure'])
        base = nav_from_scenario(scene, avoid_threats=False)
        exposure = nav_for_task_objective(base, 'exposure')
        energy = nav_for_task_objective(base, 'energy')
        self.assertFalse(base.avoid_threats)
        self.assertTrue(exposure.avoid_threats)
        self.assertFalse(energy.avoid_threats)
        self.assertIs(energy.route_router, base.route_router)
        self.assertIsNot(exposure.route_router, base.route_router)
        self.assertIs(nav_for_task_objective(base, 'exposure').route_router, exposure.route_router)
        self.assertEqual(exposure.route_router.ground_polygons, base.route_router.ground_polygons)

    def test_all_five_task_adapters_preserve_the_selected_direction(self):
        from workbench_task_editor import editor_task_types
        catalog = editor_task_types()
        for kind, preset in (('T-RCN','interop_recon'), ('T-SEC','interop_containment'),
                             ('T-PTL','interop_patrol'), ('T-ASL','interop_asl'), ('T-HLD','interop_hold')):
            _, frm = server.interop_inputs_for(preset)
            for mode in ('timeliness','energy','exposure'):
                raw = deepcopy(catalog[kind]['demo'])
                raw['params']['objective'] = mode
                scene = parse_message(message(tasks=[raw]), deepcopy(frm))
                job = to_v2_dict(scene)['jobs'][0]
                self.assertEqual(job['_behavior']['optimization_objective'], mode)
                self.assertEqual(CostModel(scene, 'timeliness').row_for(raw['task_id']), preset_for(kind, mode))

    def test_comparison_uses_copies_and_preserves_saved_task_choices(self):
        msg, frm = mixed_message(), formation(constraints=[])
        before = deepcopy(msg)
        draft = dict(request={'scenario':'interop_patrol','map_id':'source'}, message=msg, formation=frm)
        with patch('desktop_workflow.validate_draft', return_value=(draft, {})):
            result = server.compare_objectives('interop_patrol', desktop_input=draft)
        self.assertEqual(msg, before)
        self.assertEqual(len(result['results']), 3)
        self.assertTrue(all(item['assigned'] == 3 for item in result['results']))

    def test_replay_add_edit_save_reload_runs_with_three_task_directions(self):
        from tests.test_dynamic_resume import seed_bundle, write
        from workbench_replay_editor import SEED_FILE, playback_config, prepare_branch, run_seed
        from motion import MOTION_MODEL
        seed = seed_bundle()
        seed['scenario']['_meta']['interop']['message']['tasks'][0]['params']['objective'] = 'timeliness'
        seed['scenario']['jobs'][0].setdefault('_behavior', {})['optimization_objective'] = 'timeliness'
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            write(root / SEED_FILE, seed)
            write(root / 'request.json', seed['config'])
            server.run_worker(root)
            config = playback_config(root, 3)
            tasks = deepcopy(config['message']['tasks'])
            for task_id, mode in (('B', 'energy'), ('C', 'exposure')):
                task = deepcopy(tasks[0])
                task.update(task_id=task_id, target={'target_list': [[20, 5]]})
                task['params']['objective'] = mode
                tasks.append(task)
            payload = dict(source_run=root.name, sim_s=3, snapshot_token=config['snapshot_token'],
                tasks=tasks, units=config['formation']['formation']['units'], targets=[],
                exclude_tasks=[], delete_tasks=[])
            branch = prepare_branch(root, payload)
            self.assertEqual(branch['motion_model'], MOTION_MODEL)
            write(root / SEED_FILE, branch)
            reopened = playback_config(root, 4)
            self.assertEqual({t['task_id']:t['params']['objective'] for t in reopened['message']['tasks']},
                             dict(A='timeliness', B='energy', C='exposure'))
            class Recorder:
                _attached = False
                def attach(self, core, fleet):
                    self._attached = True
            recorder = Recorder()
            _, parsed, report, audit = run_seed(branch, root, recorder=recorder)
            self.assertTrue(all(job['status'] == 'succeeded' for job in report['jobs']), report['jobs'])
            task_modes = {}
            for history in recorder.planner.plan_history:
                task_modes.update(history['plan']['objective_metrics']['task_objectives'])
            self.assertEqual(task_modes, dict(A='timeliness', B='energy', C='exposure'))
            # run_seed already used the production planner; the reopened view
            # also carries the same independent directions into a fresh plan.
            plan = Planner(parsed, 'timeliness').plan()
            self.assertEqual(plan.objective_metrics['task_objectives'],
                             dict(A='timeliness', B='energy', C='exposure'))


if __name__ == '__main__':
    unittest.main()
