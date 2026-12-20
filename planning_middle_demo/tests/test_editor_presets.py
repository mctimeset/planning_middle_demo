"""New-run editor cache must not leak edits or remove planning obstacles."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from interop import map_cache
from interop.mesh_maps import deploy_fleet
from interop.urban_maps import append_map_constraints
import workbench_presets as presets


class EditorPresetTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        cache = patch.dict(os.environ, MARL_NAV_CACHE_DIR=folder.name)
        cache.start()
        self.addCleanup(cache.stop)
        self.map = dict(buildings=[dict(height_m=13, polygon=[[0,0],[1,0],[1,1]])],
                        roadside_obstacles=[])
        self.backend = Mock()
        self.backend.interop_inputs_for.return_value = ({'tasks': []}, {})

    def example(self, backend, preset, map_id):
        zones = [dict(type='threat', intensity=1), dict(type='no_go', source='manual')]
        append_map_constraints(zones, map_id, self.map)
        return dict(preset=preset, message=dict(tasks=['T1']),
                    formation=dict(constraints=zones, meta=dict(map_id=map_id,
                    map_sha256='v1', map_geometry_snapshot_gzip='snapshot',
                    map_geometry_sha256='geom')))

    def test_readback_is_independent_and_invalidates_on_template_change(self):
        with patch('workbench_presets._map_version',return_value='v1'), patch(
                'workbench_browser.configuration',side_effect=self.example) as build:
            first = presets.preview(self.backend, 'interop_hold')
            first['message']['tasks'].clear()
            second = presets.preview(self.backend, 'interop_hold')
            self.assertEqual(second['message']['tasks'], ['T1'])
            self.assertEqual(len(second['formation']['constraints']), 2)
            self.assertNotIn('map_geometry_snapshot_gzip', second['formation']['meta'])
            build.assert_called_once()
            self.backend.interop_inputs_for.return_value = ({'tasks':['T2']}, {})
            presets.preview(self.backend, 'interop_hold')
            self.assertEqual(build.call_count, 2)

    def test_restore_preserves_edits_and_rejects_mismatched_map(self):
        full = self.example(None, 'interop_hold', presets.MAP)
        request = json.loads(json.dumps(presets.compact(self.example(None, 'interop_hold', presets.MAP))))
        f = request['formation']
        f['constraints'][0]['intensity'] = 2
        with patch('workbench_presets._map_version',return_value='v2'):
            with self.assertRaises(ValueError):
                presets.restore_map(f)
        with patch('workbench_presets._map_version',return_value='v1'), patch(
                'interop.urban_maps._full_snapshot',return_value=('snapshot','geom')), patch(
                'interop.urban_maps._map_items',return_value=self.map):
            presets.restore_map(f)
            presets.restore_map(f)
        full['formation']['constraints'][0]['intensity'] = 2
        self.assertEqual(full, request)

    def test_compact_posts_restore_before_dispatch(self):
        import threading
        from urllib.request import Request, urlopen
        import workbench_server as server

        app = Mock()
        app.start.return_value = {'ok': True}
        config = presets.compact(self.example(None, 'interop_hold', presets.MAP))
        config['message']['padding'] = 'x' * 5000
        with server.LocalServer(('127.0.0.1', 0), server.make_handler(app)) as http, patch(
                'workbench_presets._map_version', return_value='v1'), patch(
                'interop.urban_maps._full_snapshot', return_value=('snapshot', 'geom')), patch(
                'interop.urban_maps._map_items', return_value=self.map), patch(
                'desktop_workflow.preview_task', return_value={'ok': True}) as preview, patch(
                'workbench_server.compare_objectives', return_value={'ok': True}) as compare:
            base = 'http://127.0.0.1:%d/api/' % http.server_port
            worker = threading.Thread(target=http.serve_forever, daemon=True)
            worker.start()
            try:
                for route, payload in [('editor/task-preview', config), ('runs', dict(edit=config)),
                                       ('compare', dict(scenario='interop_hold', desktop_input=config))]:
                    req = Request(base + route, data=json.dumps(payload).encode())
                    with urlopen(req, timeout=5) as response:
                        self.assertTrue(json.load(response)['ok'])
            finally:
                http.shutdown()
                worker.join()
        for received in [preview.call_args.args[0], app.start.call_args.args[0]['edit'],
                         compare.call_args.args[-1]]:
            self.assertEqual(received['formation'], self.example(None, 'interop_hold', presets.MAP)['formation'])

    def test_full_cache_keeps_accepting_fresh_keys(self):
        unrelated = self.root / 'external.navz'
        unrelated.write_bytes(b'keep')
        with patch.object(map_cache,'MAX_ENTRIES',2):
            for n in range(5):
                key = map_cache.identity('test', n)
                map_cache.write(key, n)
                self.assertEqual(map_cache.read(key), n)
        self.assertEqual(unrelated.read_bytes(), b'keep')
        self.assertEqual(len(list(self.root.glob('*.navz'))), 3)

    def test_deployment_checks_only_the_needed_prefix(self):
        doc = dict(bounds=[-300,-300,300,300], nodes=[[-160+i*20,-160] for i in range(20)])
        units = [dict(unit_id=str(i), platform_class='UGV') for i in range(3)]
        with patch('interop.random_tasks._point_is_clear',return_value=True) as clear:
            deploy_fleet(dict(formation=dict(units=units), constraints=[]), doc)
        self.assertEqual([u['position']['x'] for u in units], [-160,-140,-120])
        self.assertEqual(clear.call_count,3)
