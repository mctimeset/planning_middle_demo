import copy
import math
import unittest
from unittest.mock import patch

from interop.random_tasks import randomize_message


class DistantTaskTests(unittest.TestCase):
    def test_default_budget_and_explicit_user_override(self):
        import workbench_server as server
        self.assertEqual(server.validate_config(dict(scenario='interop_patrol',
                         map_id='overture_full'))['max_ticks'], 5400)
        self.assertEqual(server.validate_config(dict(scenario='interop_patrol',
                         map_id='overture_full', max_ticks=700))['max_ticks'], 700)
        self.assertEqual(server.validate_config(dict(scenario='interop_patrol',
                         map_id='overture_local'))['max_ticks'], 5400)

    def message(self):
        return dict(tasks=[dict(task_id='test', task_type='T-PTL',
            target=dict(patrol_area=[[-30,-30],[30,-30],[30,30],[-30,30]]),
            params={})])

    def placement(self, nodes, seed=1, map_id='overture_full', message=None):
        frame = dict(doc=dict(runtime={}))
        with patch('interop.random_tasks._candidate_nodes', return_value=(nodes, [], [-2000,-2000,2000,2000])), patch('interop.random_tasks._frame', return_value=frame), patch('interop.random_tasks._grid_candidates', return_value=[]):
            return randomize_message(message or self.message(), map_id, seed,
                start_point=(0,0), start_positions=[(-80,-80),(80,80)])

    def test_single_full_map_task_is_far_and_preserves_shape(self):
        message, meta = self.placement([(150,0),(300,0),(1100,0),(0,1200)])
        row = meta['placements'][0]
        self.assertGreaterEqual(row['distance_from_start_m'], 1000)
        self.assertGreaterEqual(row['initial_clearance_m'], 800)
        polygon = message['tasks'][0]['target']['patrol_area']
        self.assertEqual(math.dist(polygon[0], polygon[1]), 60)
        self.assertTrue(row['remote'])

    def test_no_nearby_fallback_and_input_is_not_mutated(self):
        original = self.message()
        expected = copy.deepcopy(original)
        with self.assertRaisesRegex(ValueError, '距离'):
            self.placement([(150,0),(500,0),(900,0)], message=original)
        self.placement([(1100,0)], message=original)
        self.assertEqual(original, expected)

    def test_containment_assembly_moves_with_far_target(self):
        task = self.message()
        task['tasks'][0].update(task_type='T-SEC',
            target=dict(defense_area=[[-30,-30],[30,-30],[30,30],[-30,30]]),
            params=dict(assembly_point=[0,60]))
        moved, _ = self.placement([(1200,0)], message=task)
        self.assertEqual(moved['tasks'][0]['params']['assembly_point'], [1200,60])

    def test_seed_is_reproducible_and_local_map_keeps_nearby_policy(self):
        nodes = [(150,0),(1100,0),(1200,0),(0,1300)]
        self.assertEqual(self.placement(nodes), self.placement(nodes))
        _, meta = self.placement([(150,0),(200,0)], map_id='overture_local')
        self.assertLess(meta['placements'][0]['distance_from_start_m'], 1000)


if __name__ == '__main__':
    unittest.main()
