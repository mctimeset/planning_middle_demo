"""Exercise workbench input boundaries and HTTP output, without changing old runs."""
import hashlib
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import workbench_server as server
from workbench_server import (LocalServer, Workbench, load_run, make_handler,
                              run_worker, validate_config)


class ConfigTests(unittest.TestCase):
    def test_defaults_match_local_city_motion(self):
        c = validate_config({})
        self.assertEqual((c['scenario'], c['motion'], c['avoid']),
                         ('interop_containment', 'real', True))

    def test_invalid_requests_never_reach_runner(self):
        for request in [[], {'scenario': '../secret'}, {'mode': 'shell'},
                        {'max_ticks': True}, {'max_ticks': 7201},
                        {'motion': 'teleport'}, {'scenario': 'fleet_demo'},
                        {'objective': 'unsupported'}, {'avoid': 'false'},
                        {'command': 'arbitrary command'}]:
            with self.subTest(request=request), self.assertRaises(ValueError):
                validate_config(request)

    def test_objective_exposure_and_legacy_dispersion(self):
        c = validate_config({'scenario': 'interop_containment', 'objective': 'exposure'})
        self.assertEqual(c['objective'], 'exposure')
        # 2026-11：旧名 dispersion 归一为 exposure，旧请求仍可复跑。
        c = validate_config({'scenario': 'interop_containment', 'objective': 'dispersion'})
        self.assertEqual(c['objective'], 'exposure')

    def test_balanced_is_a_fourth_objective(self):
        c = validate_config({'scenario': 'interop_containment', 'objective': 'balanced'})
        self.assertEqual(c['objective'], 'balanced')

    def test_run_no_longer_emits_standalone_html(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            request = dict(scenario='interop_containment', mode='normal', motion='real',
                           avoid=True, behavior=True, max_ticks=12,
                           objective='makespan', planner='interop')
            (out / 'request.json').write_text(json.dumps(request), encoding='utf-8')
            run_worker(out)
            self.assertTrue((out / 'report.json').is_file())
            self.assertTrue((out / 'summary.txt').is_file())
            self.assertFalse((out / 'report.html').exists())
            self.assertFalse((out / 'trajectory.html').exists())
            self.assertFalse((out / 'report.md').exists())
            self.assertFalse((out / 'ros2_commands.txt').exists())
            self.assertTrue((out / 'ros2_plan_node.py').is_file())
            self.assertTrue((out / 'trace.jsonl').is_file())
            self.assertNotIn('事件（', (out / 'summary.txt').read_text(encoding='utf-8'))
            manifest = json.loads((out / 'manifest.json').read_bytes())
            for name, expected in [('scenario.json', manifest['scenario_sha256']),
                                   ('input_formation.json', manifest['inputs']['formation_sha256']),
                                   ('input_message.json', manifest['inputs']['message_sha256'])]:
                self.assertEqual(hashlib.sha256((out / name).read_bytes()).hexdigest(), expected, name)
            for name in ('input_formation.json', 'planning_history.json'):
                raw = (out / name).read_text(encoding='utf-8')
                self.assertEqual(raw, json.dumps(json.loads(raw), ensure_ascii=False, separators=(',', ':')))

    def test_fitted_patrol_target_crosses_the_patrol_lane(self):
        """The map-scale default target must remain observable from the loop.

        This is a draft-level contract check. The full real-motion regression
        is kept in test_air_motion_completion and the dated acceptance run so
        the routine unit suite does not spend several minutes simulating all
        5400 ticks.
        """
        from interop.demo_defaults import fit_demo_area_defaults
        message, formation = server.interop_inputs_for('interop_patrol')
        draft = fit_demo_area_defaults(
            message, [-1881.077, -2407.743, 1881.077, 2407.743])
        task = draft['tasks'][0]
        polygon = task['target']['patrol_area']
        target = task['params']['observation_target']
        left = min(point[0] for point in polygon)
        right = max(point[0] for point in polygon)
        top = max(point[1] for point in polygon)
        self.assertLess(target['start'][0], left)
        self.assertGreater(target['goal'][0], right)
        self.assertEqual((target['start'][1], target['goal'][1]),
                         (top, top))

    def test_five_current_scenarios_only(self):
        from workbench_server import SCENARIOS
        self.assertEqual(len(SCENARIOS), 5)
        for key in ('simple_city', 'fleet_demo', 'asl_city', 'interop_neutral', 'interop_relay', 'assault_city'):
            with self.assertRaises(ValueError):
                validate_config(dict(scenario=key, motion='real'))
        for key in SCENARIOS:
            with self.assertRaises(ValueError):
                validate_config(dict(scenario=key, motion='teleport'))

    def test_default_run_uses_latest_available_record(self):
        catalog = Workbench().catalog()
        expected=next((r['id'] for r in catalog['runs'] if r['available']),None)
        self.assertEqual(catalog['default_run'],expected)

    def test_detailed_record_has_global_route_times(self):
        catalog = Workbench().catalog()
        detailed = [r for r in catalog['runs'] if r['behavior_details']]
        if not detailed:
            self.skipTest('No detailed workbench recording available')
        data = load_run(detailed[0]['id'])
        snapshots = [e for e in data['trace'] if e.get('event', {}).get('kind')
                     == 'behavior_detail']
        routes = [(e, r) for e in snapshots for r in e['event']['routes']]
        self.assertTrue(routes)
        for event, route in routes:
            self.assertEqual(route['recorded_at_sim_s'], event['sim_s'])
            self.assertGreaterEqual(event['sim_s'], route['t'])
            # A blocked diagnostic intentionally contains only the last legal
            # position; it is not an executable route and must remain visible.
            if route.get('mode', '').endswith('_blocked'):
                self.assertEqual(len(route['path']), 1)
                self.assertEqual(route['length'], 0)
                self.assertFalse(route['straight_line_ok'])
            else:
                self.assertGreaterEqual(len(route['path']), 2)


class HttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = LocalServer(('127.0.0.1', 0), make_handler(Workbench()))
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join()

    def request(self, method, url, body=None, headers=None):
        # Four objective plans over the 50-platform template can take about
        # two minutes on the local mesh map; this is planning work, not a hang.
        conn = HTTPConnection('127.0.0.1', self.server.server_port, timeout=240)
        conn.request(method, url, body=body, headers=headers or {})
        r = conn.getresponse()
        result = (r.status, r.read())
        conn.close()
        return result

    def test_capabilities_does_not_scan_history(self):
        with patch.object(server, 'run_roots', side_effect=AssertionError('history scan')):
            code, body = self.request('GET', '/api/capabilities')
        self.assertEqual(code, 200)
        data = json.loads(body)
        self.assertEqual(data['outputs_root'], str(server.OUTPUTS.resolve()))
        self.assertIn('interop_bench_multitask', data['templates'])
        self.assertNotIn('runs', data)

    def test_catalog_and_static(self):
        code, body = self.request('GET', '/api/catalog')
        self.assertEqual(code, 200)
        self.assertIn('runs', json.loads(body))
        self.assertEqual([m['id'] for m in json.loads(body)['maps']], ['overture_full'])
        code, maps = self.request('GET', '/api/maps')
        self.assertEqual(code, 200)
        self.assertTrue({'overture_full', 'overture_local', 'downtown'} <= {m['id'] for m in json.loads(maps)})
        code, body = self.request('GET', '/')
        self.assertEqual(code, 200)
        html = body.decode()
        self.assertIn('动作回放', html)
        self.assertIn('value="energy"', html)
        self.assertIn('value="exposure"', html)
        self.assertIn('id="compare-panel"', html)
        self.assertIn('id="report-objective"', html)
        self.assertIn('id="run-compare-card"', html)
        self.assertIn('id="show-threats"', html)
        self.assertIn('id="overview-tabs"', html)
        self.assertNotIn('id="page-original"', html)

    def test_bad_body_and_external_origin_are_rejected(self):
        self.assertEqual(self.request('POST', '/api/runs', '[]')[0], 400)
        self.assertEqual(self.request('POST', '/api/runs', '{}',
                                     {'Origin': 'https://example.com'})[0], 403)

    def test_objective_compare_endpoint(self):
        body = json.dumps({'scenario': 'interop_patrol'})
        code, payload = self.request('POST', '/api/compare', body)
        self.assertEqual(code, 200)
        data = json.loads(payload)
        self.assertEqual([x['objective'] for x in data['results']],
                         ['timeliness', 'energy', 'exposure'])
        self.assertTrue(data['threats'])
        self.assertEqual(self.request('POST', '/api/compare',
                                      json.dumps({'scenario': 'asl_city'}))[0], 400)

    def test_files_cannot_escape_allowlist(self):
        for path in ['/artifacts/avoid_run/../../workbench_server.py',
                     '/api/runs/..', '/api/source/unknown', '/workbench_server.py']:
            self.assertIn(self.request('GET', path)[0], (400, 404))

    def test_second_server_cannot_reuse_same_port(self):
        with self.assertRaises(OSError):
            LocalServer(('127.0.0.1', self.server.server_port), make_handler(Workbench()))


if __name__ == '__main__':
    unittest.main()
