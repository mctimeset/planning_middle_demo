from copy import deepcopy
import unittest
from unittest.mock import patch

import desktop_workflow
import workbench_server as backend
from interop.geometry import point_in_polygon
from interop.message import parse_message
from interop.random_tasks import _clear_points, randomize_message
from interop.scheduler import Planner


class OfflineReplayPlacementTests(unittest.TestCase):
    def test_reported_seed_checks_retained_sdf_walls_before_placing_gates(self):
        # This is the recorded six-seat regression input. Current new-run
        # defaults require sixteen seats and are a different placement problem.
        message_name,formation_name=backend.INTEROP_PAIRS['interop_containment']
        message=backend.read_json(backend.SCENARIO_DIR/message_name)
        _,formation=backend.interop_inputs_for('interop_containment')
        original = deepcopy((message, formation))
        draft, _ = desktop_workflow.validate_draft(backend, dict(
            message=message, formation=formation, request=dict(
                scenario='interop_containment', map_id='residential',
                randomize_tasks=True, task_seed=238319177, reseed_on_run=False)))
        self.assertEqual((message, formation), original)
        constraints = draft['formation']['constraints']
        self.assertTrue(any(c.get('constraint_id') == 'SDF-env_walls_south-collision' for c in constraints))
        for task in draft['message']['tasks']:
            for point in _clear_points(task):
                for constraint in constraints:
                    if constraint['type'] == 'no_go':
                        self.assertFalse(point_in_polygon(point, constraint['area']['polygon']),
                                         (task['task_id'], point, constraint['constraint_id']))
        plan = Planner(parse_message(draft['message'], draft['formation'])).plan()
        self.assertEqual(len(plan.assignments), 6)
        self.assertFalse(plan.unassigned)

    def test_no_candidate_does_not_drop_authored_obstacles(self):
        message = dict(tasks=[dict(task_id='T', task_type='T-HLD',
                                   target={'key_point': [0, 0]}, params={})])
        wall = dict(type='no_go', area={'polygon': [[-10, -10], [10, -10], [10, 10], [-10, 10]]})
        original = deepcopy((message, wall))
        with patch('interop.random_tasks._candidate_nodes', return_value=([(0, 0)], [], [-200, -200, 200, 200])):
            with self.assertRaisesRegex(ValueError, '无法'):
                randomize_message(message, 'residential', 1, constraints=[wall])
        self.assertEqual((message, wall), original)

    def test_reading_saved_geometry_does_not_randomize_it(self):
        message, formation = backend.interop_inputs_for('interop_containment')
        draft, _ = desktop_workflow.validate_draft(backend, dict(
            message=message, formation=formation, request=dict(
                scenario='interop_containment', randomize_tasks=True,
                task_seed=238319177)), materialize_inputs=False)
        self.assertEqual(draft['message'], message)
        self.assertEqual(draft['formation'], formation)


if __name__ == '__main__':
    unittest.main()
