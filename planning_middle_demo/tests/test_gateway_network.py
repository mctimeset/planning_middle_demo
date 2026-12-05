"""Dual-port HTTP transport, lifecycle and forwarding into current task inputs."""
from copy import deepcopy
from http.client import HTTPConnection, HTTPResponse
import json
import socket
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import Mock, patch

import workbench_server as backend
from interop.gateway import Gateway, GatewayService, build_parser
from tests.test_interface_migration import TOP, command


class GatewayNetworkTests(unittest.TestCase):
    def setUp(self):
        self.gateway = Gateway()
        self.service = GatewayService(self.gateway, ports=(0, 0)).start()
        self.ports = [s.server_port for s in self.service.servers]
        self.addCleanup(self.service.stop)

    def request(self, port, path='/health', payload=None, host='127.0.0.1'):
        client = HTTPConnection(host, port, timeout=90)
        try:
            raw = json.dumps(payload, ensure_ascii=False).encode('utf-8') if payload is not None else None
            client.request('POST' if raw is not None else 'GET', path, raw,
                           {'Content-Type': 'application/json'})
            response = client.getresponse()
            return response.status, json.loads(response.read())
        finally:
            client.close()

    def test_dual_port_lifecycle_and_health(self):
        self.assertEqual(len(self.ports), 2)
        for port in self.ports:
            status, response = self.request(port)
            self.assertEqual(status, 200)
            self.assertEqual([x['port'] for x in response['listeners']], self.ports)
            self.assertTrue(all(x['host'] == '0.0.0.0' for x in response['listeners']))
        threads = list(self.service.threads)
        self.service.stop()
        self.assertTrue(all(not t.is_alive() for t in threads))
        for port in self.ports:
            with self.assertRaises(OSError):
                socket.create_connection(('127.0.0.1', port), timeout=.2)

    def test_sequential_top_tasks_keep_order_and_original_coordinates(self):
        for index in range(3):
            value = dict(TOP, goal_id='NETWORK-%d' % index)
            before = deepcopy(value)
            status, response = self.request(self.ports[0], '/api/sendTopGoal', value)
            self.assertEqual(status, 200)
            self.assertEqual(response['data']['goal_id'], value['goal_id'])
            self.assertEqual(self.gateway.top_task.area_points, TOP['area_points'])
            self.assertEqual(before, value)
        self.assertEqual(self.gateway.top_task.goal_id, 'NETWORK-2')

    def test_busy_request_is_rejected_without_blocking_health(self):
        with self.gateway.request_lock:
            self.assertTrue(self.request(self.ports[0])[1]['busy'])
            code, response = self.request(self.ports[1], '/api/sendCommand', command())
            self.assertEqual(code, 409)
            self.assertFalse(response['success'])
        self.assertFalse(self.request(self.ports[0])[1]['busy'])

    def test_non_loopback_ipv4_health_and_task(self):
        addresses = [x[4][0] for x in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
                     if not x[4][0].startswith('127.')]
        if not addresses:
            self.skipTest('当前环境没有非回环 IPv4 地址')
        host = addresses[0]
        self.assertEqual(self.request(self.ports[0], host=host)[0], 200)
        code, response = self.request(self.ports[0], '/api/sendTopGoal', TOP, host)
        self.assertEqual(code, 200)
        self.assertEqual(response['data']['goal_id'], TOP['goal_id'])
        print('Non-loopback IPv4 HTTP verified: '+host, flush=True)

    def raw_request(self, raw, shutdown=False):
        with socket.create_connection(('127.0.0.1', self.ports[0]), timeout=3) as client:
            client.sendall(raw)
            if shutdown:
                client.shutdown(socket.SHUT_WR)
            response = HTTPResponse(client)
            response.begin()
            return response.status, json.loads(response.read())

    def test_malformed_and_incomplete_body_leave_receiver_usable(self):
        for body in (b'{', b'\xff', b'{}'):
            raw = b'POST /api/sendTopGoal HTTP/1.0\r\nContent-Length: %d\r\n\r\n' % len(body) + body
            self.assertEqual(self.raw_request(raw)[0], 400)
        self.assertEqual(self.raw_request(b'POST /api/sendTopGoal HTTP/1.0\r\nContent-Length: 30\r\n\r\n{}', True)[0], 400)
        self.assertEqual(self.raw_request(b'POST /api/sendTopGoal HTTP/1.0\r\nContent-Length: 1048577\r\n\r\n')[0], 400)
        self.assertTrue(self.request(self.ports[0])[1]['success'])

    def test_incomplete_body_times_out_and_service_recovers(self):
        with patch('interop.gateway.REQUEST_TIMEOUT_S', .15):
            code, response = self.raw_request(b'POST /api/sendTopGoal HTTP/1.0\r\nContent-Length: 30\r\n\r\n{}')
        self.assertEqual(code, 408)
        self.assertFalse(response['success'])
        self.assertTrue(self.request(self.ports[1])[1]['success'])

    def test_disconnect_does_not_prevent_next_command(self):
        with socket.create_connection(('127.0.0.1', self.ports[0])) as client:
            client.sendall(b'POST /api/sendTopGoal HTTP/1.0\r\nContent-Length: 30\r\n\r\n{')
        self.assertEqual(self.request(self.ports[0])[0], 200)

    def test_failed_second_bind_rolls_back_first_listener(self):
        with socket.socket() as occupied:
            occupied.bind(('0.0.0.0', 0))
            occupied.listen()
            service = GatewayService(Gateway(), ports=(0, occupied.getsockname()[1]))
            with self.assertRaises(OSError):
                service.start()
            self.assertEqual(service.servers, [])
            self.assertEqual(service.threads, [])

    def test_forwarding_uses_current_top_and_command_processing(self):
        with tempfile.TemporaryDirectory() as output, patch.object(backend, 'OUTPUTS', Path(output)):
            app = backend.Workbench()
            http = backend.LocalServer(('127.0.0.1', 0), backend.make_handler(app))
            thread = threading.Thread(target=http.serve_forever, daemon=True)
            thread.start()
            self.gateway.workbench_url = 'http://127.0.0.1:%d' % http.server_port
            try:
                with patch.object(app, 'start', return_value={'id':'network-run','state':'running'}) as start:
                    code, response = self.request(self.ports[0], '/api/sendTopGoal', TOP)
                    self.assertEqual(code, 200)
                    self.assertTrue(response['data']['auto_run']['started'])
                    inputs = start.call_args.kwargs['desktop_input']
                    self.assertEqual(inputs['message']['tasks'][0]['target']['area'],
                                     [[p['x'],p['y'],p['z']] for p in TOP['area_points']])
                base = dict(mode='run', run_id='network-run', scenario='zkk_task', **inputs)
                (Path(output)/'command-run').mkdir()
                with patch.object(app, 'command_base', return_value=base), patch.object(app, 'start', return_value={'id':'command-run'}):
                    sequences = []
                    for index in range(2):
                        code, response = self.request(self.ports[1], '/api/sendCommand', command())
                        self.assertEqual(code, 200)
                        self.assertTrue(response['data']['auto_run']['started'], response['data']['auto_run'])
                        self.assertEqual(response['data']['frames'][0]['object_id'], 101)
                        sequences.append(response['data']['frames'][0]['seq'])
                self.assertLess(sequences[0], sequences[1])
            finally:
                http.shutdown()
                http.server_close()
                thread.join()

    def test_unavailable_workbench_returns_structured_failure(self):
        with socket.socket() as unused:
            unused.bind(('127.0.0.1', 0))
            port = unused.getsockname()[1]
        self.gateway.workbench_url = 'http://127.0.0.1:%d' % port
        code, response = self.request(self.ports[0], '/api/sendTopGoal', TOP)
        self.assertEqual(code, 200)
        self.assertFalse(response['data']['auto_run']['started'])
        self.assertTrue(response['data']['auto_run']['error'])

    def test_standalone_network_default(self):
        args = build_parser().parse_args([])
        self.assertEqual((args.host, args.top_port, args.command_port), ('0.0.0.0', 8075, 50000))

    def test_workbench_lan_start_and_interrupt_close_both_receivers(self):
        original = GatewayService.start
        observed = []
        def start(service):
            original(service)
            observed.append((service, [s.server_port for s in service.servers]))
            return service
        with tempfile.TemporaryDirectory() as output, patch.object(backend, 'OUTPUTS', Path(output)), \
             patch.object(sys, 'argv', ['workbench_server.py','--lan','--port','0','--top-port','0','--command-port','0']), \
             patch.object(GatewayService, 'start', autospec=True, side_effect=start), \
             patch.object(backend.LocalServer, 'serve_forever', side_effect=KeyboardInterrupt):
            backend.main()
        self.assertEqual(len(observed), 1)
        service, ports = observed[0]
        self.assertTrue(service.gateway.workbench_url.startswith('http://127.0.0.1:'))
        self.assertFalse(service.servers)
        for port in ports:
            with self.assertRaises(OSError):
                socket.create_connection(('127.0.0.1', port), timeout=.2)

    def test_workbench_conflict_preserves_context_and_retry_can_start(self):
        self.gateway.handle_zkk_task(TOP)
        old_task = self.gateway.top_task
        old_message = deepcopy(self.gateway.message)
        old_state = deepcopy(self.gateway.link.state_snapshot())
        incoming = dict(TOP, battle_id='new-battle', goal_id='NEW-TOP')
        with tempfile.TemporaryDirectory() as output, patch.object(backend, 'OUTPUTS', Path(output)):
            app = backend.Workbench()
            app.process = Mock(poll=Mock(return_value=None))
            app.current = 'existing-run'
            http = backend.LocalServer(('127.0.0.1', 0), backend.make_handler(app))
            thread = threading.Thread(target=http.serve_forever, daemon=True)
            thread.start()
            self.gateway.workbench_url = 'http://127.0.0.1:%d' % http.server_port
            try:
                with patch('interop.top_task_demo.build_demo_input', side_effect=AssertionError('busy receiver must not prepare another run')):
                    code, response = self.request(self.ports[0], '/api/sendTopGoal', incoming)
                result = response['data']['auto_run']
                self.assertEqual(code, 200)
                self.assertFalse(result['started'])
                self.assertEqual(result['workbench_status'], 409)
                self.assertIn('已有运行', result['error'])
                self.assertIs(self.gateway.top_task, old_task)
                self.assertEqual(self.gateway.message, old_message)
                self.assertEqual(self.gateway.link.state_snapshot(), old_state)
                self.assertEqual(app.current, 'existing-run')
                app.process = None
                with patch.object(app, 'start', return_value={'id':'retry-run'}):
                    code, response = self.request(self.ports[0], '/api/sendTopGoal', incoming)
                self.assertTrue(response['data']['auto_run']['started'])
                self.assertEqual(self.gateway.top_task.battle_id, 'new-battle')
            finally:
                http.shutdown()
                http.server_close()
                thread.join()

    def test_workbench_disconnected_response_is_contained(self):
        handler = backend.make_handler(None)
        for failure in (ConnectionAbortedError(10053, 'closed'), ConnectionResetError('reset')):
            peer = SimpleNamespace(send_response=Mock(), send_header=Mock(), end_headers=Mock(),
                wfile=SimpleNamespace(write=Mock(side_effect=failure)),
                client_address=('127.0.0.1',1234), path='/api/interfaces/status')
            with self.assertLogs('workbench_server', level='WARNING'):
                handler.send(peer, {'success':True})
            self.assertTrue(peer.close_connection)

    def test_status_reads_bounds_without_constructing_map_geometry(self):
        with tempfile.TemporaryDirectory() as output, patch.object(backend, 'OUTPUTS', Path(output)):
            app = backend.Workbench()
            with patch('interop.urban_maps._map_items', side_effect=AssertionError('status must not build geometry')):
                response = app.interface_status()
            self.assertTrue(response['success'])
            self.assertEqual(len(response['coordinate_system']['bounds']), 4)


if __name__ == '__main__':
    unittest.main()
