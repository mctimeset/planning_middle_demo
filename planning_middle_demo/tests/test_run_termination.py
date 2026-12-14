"""Termination is cooperative first and has a bounded forced fallback."""
from http.client import HTTPConnection
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from run_control import request_stop, stop_requested
from tests.test_strict_roads import inputs


class RunTerminationTests(unittest.TestCase):
    def test_worker_observes_stop_and_publishes_a_partial_report(self):
        import workbench_server as backend
        message, formation = inputs('free')
        config = backend.validate_config(dict(
            scenario='interop_patrol',
            max_ticks=10,
            randomize_tasks=False,
            reseed_on_run=False,
        ))
        draft = dict(request=config, message=message, formation=formation)
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / 'stop_cooperative'
            out.mkdir()
            (out / 'request.json').write_text(
                json.dumps(config), encoding='utf-8')
            (out / 'desktop_input.json').write_text(
                json.dumps(draft), encoding='utf-8')
            request_stop(out)
            self.assertTrue(stop_requested(out))
            with patch.object(backend, 'OUTPUTS', Path(directory)), \
                    patch('desktop_workflow.validate_draft',
                          return_value=(draft, {})):
                backend.run_worker(out)
            report = backend.read_json(out / 'report.json')
            self.assertTrue(report['manual_stopped'])
            self.assertEqual(report['termination_reason'], 'user_stopped')
            self.assertEqual(report['simulated_until_s'], 0)
            self.assertFalse(report['limit_reached'])

    def test_unresponsive_worker_is_stopped_after_grace_period(self):
        import workbench_server as backend
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(backend, 'OUTPUTS', Path(directory)):
            out = Path(directory) / 'stop_forced'
            out.mkdir()
            (out / 'run_record.json').write_text(json.dumps(dict(
                run_id=out.name, state='created')), encoding='utf-8')
            process = subprocess.Popen(
                [sys.executable, '-c', 'import time; time.sleep(60)'],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            app = backend.Workbench()
            app.process = process
            app.current = out.name
            try:
                with patch.object(backend, 'RUN_STOP_GRACE_S', 0.05), \
                        patch.object(backend, 'RUN_KILL_WAIT_S', 1):
                    reply = app.stop(out.name)
                    self.assertTrue(reply['stopping'])
                    self.assertTrue(stop_requested(out))
                    deadline = time.monotonic() + 5
                    while app.status()['state'] == 'running':
                        if time.monotonic() >= deadline:
                            self.fail('终止请求未在限定时间内完成')
                        time.sleep(0.02)
                status = app.status()
                self.assertEqual(status['state'], 'stopped')
                record = backend.read_json(out / 'run_record.json')
                self.assertEqual(record['state'], 'stopped')
                self.assertEqual(record['termination_reason'], 'user_stopped')
                self.assertEqual(record['termination_method'], 'forced')
                progress = backend.read_json(out / 'progress.json')
                self.assertEqual(progress['stage'], 'stopped')
                self.assertEqual(progress['label'], '已终止')
                from workbench_records import run_record
                record = run_record(out, process=status)
                self.assertEqual(record['state'], 'stopped')
                self.assertIn('已终止', record['status_label'])
                repeated = app.stop(out.name)
                self.assertFalse(repeated['stopping'])
                self.assertTrue(repeated['stopped'])
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=5)

    def test_http_termination_endpoint_returns_the_stopping_state(self):
        import workbench_server as backend
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(backend, 'OUTPUTS', Path(directory)):
            out = Path(directory) / 'stop_http'
            out.mkdir()
            (out / 'run_record.json').write_text(json.dumps(dict(
                run_id=out.name, state='created')), encoding='utf-8')
            process = subprocess.Popen(
                [sys.executable, '-c', 'import time; time.sleep(60)'],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            app = backend.Workbench()
            app.process = process
            app.current = out.name
            server = backend.LocalServer(
                ('127.0.0.1', 0), backend.make_handler(app))
            thread = threading.Thread(
                target=server.serve_forever, daemon=True)
            thread.start()
            try:
                with patch.object(backend, 'RUN_STOP_GRACE_S', 0.05), \
                        patch.object(backend, 'RUN_KILL_WAIT_S', 1):
                    connection = HTTPConnection(
                        '127.0.0.1', server.server_port, timeout=5)
                    connection.request(
                        'POST',
                        '/api/runs/%s/stop' % out.name,
                        body='{}',
                        headers={'Content-Type': 'application/json'},
                    )
                    response = connection.getresponse()
                    body = json.loads(response.read())
                    connection.close()
                self.assertEqual(response.status, 200)
                self.assertTrue(body['stopping'])
                self.assertEqual(body['process']['state'], 'running')
                process.wait(timeout=5)
                self.assertIsNotNone(process.poll())
            finally:
                server.shutdown()
                server.server_close()
                thread.join(timeout=5)
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=5)


if __name__ == '__main__':
    unittest.main()
