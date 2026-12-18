import unittest
from unittest.mock import patch

from interop import urban_maps
from map_coordinates import STANDARD
import workbench_maps


class WorkbenchCatalogCleanupTests(unittest.TestCase):
    def test_workbench_catalog_reads_only_full_map(self):
        document = dict(bounds=[0, 0, 100, 100], coordinate_system=STANDARD, buildings=[], roads=[], obstacles=[])
        with patch.object(urban_maps, 'load_map', return_value=document) as load:
            catalog = workbench_maps.map_catalog()
        load.assert_called_once_with('overture_full')
        self.assertEqual([item['id'] for item in catalog], ['overture_full'])

    def test_library_catalog_retains_historical_map_support(self):
        document = dict(bounds=[0, 0, 100, 100], coordinate_system=STANDARD, buildings=[], roads=[], obstacles=[])
        with patch.object(urban_maps, 'load_map', return_value=document):
            catalog = urban_maps.map_catalog()
        self.assertIn('overture_local', [item['id'] for item in catalog])
        self.assertIn('downtown', [item['id'] for item in catalog])

    def test_new_templates_use_full_map_scenarios(self):
        import workbench_server as backend
        import workbench_browser
        templates = workbench_browser.templates(backend)
        self.assertEqual(set(templates), set(backend.SCENARIOS) | {
            'interop_overture_navigation', 'interop_bench_multitask', 'interop_platform_attack'})
        for scenario in templates:
            self.assertEqual(backend.validate_config(dict(scenario=scenario))['map_id'],
                             'source' if scenario=='interop_platform_attack' else 'overture_full')
        self.assertEqual(backend.validate_config({})['mode'], 'normal')

    def test_full_map_multitask_defaults_and_seed_control(self):
        import workbench_server as backend
        request = backend.validate_config(dict(scenario='interop_bench_multitask'))
        self.assertEqual(request['map_id'], 'overture_full')
        self.assertTrue(request['randomize_tasks'])
        self.assertGreater(request['task_seed'], 0)
        frozen = backend.validate_config(dict(scenario='interop_bench_multitask',
            randomize_tasks=False, task_seed=787544501))
        self.assertFalse(frozen['reseed_on_run'])
        self.assertEqual(frozen['task_seed'], 787544501)
        message, _ = backend.interop_inputs_for(request['scenario'])
        self.assertEqual(len(message['tasks']), 5)
        self.assertEqual({task['task_type'] for task in message['tasks']},
                         {'T-SEC', 'T-PTL', 'T-RCN', 'T-HLD', 'T-ASL'})


if __name__ == '__main__':
    unittest.main()
