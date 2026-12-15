import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import workbench_server as backend


class WorkbenchCapabilitiesTests(unittest.TestCase):
    def test_launcher_skips_same_version_server_without_road_support(self):
        self.check_launcher(False)

    def test_launcher_reuses_server_with_road_support(self):
        self.check_launcher(True)

    def test_launcher_skips_same_version_server_without_multitask_menu(self):
        self.check_launcher(True, supports_multitask=False)

    def test_launcher_skips_another_installation_or_data_directory(self):
        for key in ('app_root', 'outputs_root'):
            with self.subTest(key=key):
                self.check_launcher(True, mismatch=key)

    def test_launcher_creates_nested_data_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp) / 'data' / 'runs'
            with patch.object(backend, 'OUTPUTS', directory):
                self.check_launcher(True)
            self.assertTrue(directory.is_dir())

    def check_launcher(self, supports_roads, supports_multitask=True, mismatch=None):
        catalog = dict(service='planning-middle-workbench/v1',
                       version=backend.WORKBENCH_VERSION,
                       app_root=str(backend.ROOT.resolve()),
                       outputs_root=str(backend.OUTPUTS.resolve()),
                       features=dict(planner=True))
        if mismatch:
            catalog[mismatch] += '-other'
        if supports_roads:
            catalog['features']['ground_road_mode'] = True
        if supports_multitask:
            catalog['templates'] = {'interop_bench_multitask': {}}
        fresh = Mock(server_port=8767)
        fresh.serve_forever.side_effect = KeyboardInterrupt
        response = io.BytesIO(json.dumps(catalog).encode())
        with patch('sys.argv', ['workbench_server.py', '--open']), \
                patch.object(backend, 'LocalServer', side_effect=[OSError, fresh]) as create, \
                patch.object(backend, 'urlopen', return_value=response) as probe, \
                patch.object(backend.webbrowser, 'open') as open_page:
            backend.main()
        probe.assert_called_once_with('http://127.0.0.1:8766/api/capabilities', timeout=2)
        if supports_roads and supports_multitask and not mismatch:
            self.assertEqual(create.call_count, 1)
            open_page.assert_called_once_with('http://127.0.0.1:8766/')
            fresh.serve_forever.assert_not_called()
        else:
            self.assertEqual(create.call_count, 2)
            self.assertEqual(create.call_args.args[0], ('127.0.0.1', 8767))
            open_page.assert_called_once_with('http://127.0.0.1:8767/')
            fresh.serve_forever.assert_called_once()

    def test_unknown_request_fields_are_identified(self):
        with self.assertRaisesRegex(ValueError, 'unsupported_example'):
            backend.validate_config(dict(unsupported_example=True))


if __name__ == '__main__':
    unittest.main()
