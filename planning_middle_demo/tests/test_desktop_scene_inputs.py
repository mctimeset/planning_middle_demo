import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import desktop_workflow
import workbench_server as backend
from interop.geometry import point_in_polygon


class DesktopSceneInputs(unittest.TestCase):
    def setUp(self):
        original = backend.validate_config
        patcher = patch.object(backend, 'validate_config',
            lambda payload: original(dict(payload or {}, randomize_tasks=False)))
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_five_templates_keep_fleet_identity_and_deploy_legally(self):
        original = backend.read_json(backend.ROOT / 'scenarios/sdf_initial_state.json')
        expected = {r['no']+10 if 41 <= r['no'] <= 50 else r['no']
                    for r in original['robots']}
        for key in ('interop_containment', 'interop_hold', 'interop_patrol',
                    'interop_recon', 'interop_asl'):
            config = desktop_workflow.get_config(backend, key)
            draft = config['draft']
            units = draft['formation']['formation']['units']
            self.assertEqual(len(units), 50)
            self.assertEqual({u['robot_id'] for u in units}, expected)
            self.assertEqual(len({
                (round(float(u['position']['x']), 3),
                 round(float(u['position']['y']), 3))
                for u in units
            }), 50)
            self.assertEqual(draft['request']['map_id'], 'overture_full')
            self.assertGreater(config['summary']['map']['buildings'], 0)
            self.assertTrue(any(c['type'] == 'threat' for c in draft['formation']['constraints']))

    def test_recon_area_and_search_starts_use_current_local_map(self):
        draft = desktop_workflow.get_config(backend, 'interop_recon')['draft']
        task = draft['message']['tasks'][0]
        area = task['target']['area']
        center = [sum(p[i] for p in area)/len(area) for i in (0, 1)]
        repeated=desktop_workflow.get_config(backend, 'interop_recon')['draft']
        self.assertEqual(area,repeated['message']['tasks'][0]['target']['area'])
        self.assertEqual(draft['message']['_meta']['task_placement']['mode'],'fixed_template')
        for point in task['params']['search_points']:
            self.assertTrue(point_in_polygon(point, area))

    def test_demo_selection_rejects_outdated_inputs_and_short_runs(self):
        template = desktop_workflow.get_config(backend, 'interop_patrol')['draft']
        with tempfile.TemporaryDirectory() as directory, patch.object(backend, 'OUTPUTS', Path(directory)):
            out = Path(directory) / 'workbench_fixture'
            out.mkdir()
            (out / 'report.json').write_text('{}')
            def save(draft):
                (out / 'manifest.json').write_text(json.dumps({'workbench_config': draft['request']}))
                (out / 'desktop_input.json').write_text(json.dumps(draft))
            old = json.loads(json.dumps(template))
            old['formation']['formation']['units'][0]['position']['x'] = -140
            save(old)
            self.assertIsNone(desktop_workflow.find_demo(backend, 'interop_patrol')['id'])
            old = json.loads(json.dumps(template)); old['request']['max_ticks'] = 10
            save(old)
            self.assertIsNone(desktop_workflow.find_demo(backend, 'interop_patrol')['id'])
            save(template)
            self.assertEqual(desktop_workflow.find_demo(backend, 'interop_patrol')['id'], out.name)
            self.assertEqual(backend.read_json(out / 'desktop_input.json'), template)
