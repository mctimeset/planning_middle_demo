"""Validate measurement boundaries and per-request HTTP timing metadata."""
from http.client import HTTPConnection, HTTPResponse
import json
import socket
import threading
import unittest
from unittest.mock import patch

from interop.gateway import Gateway, GatewayService
from interop.gateway_timing import ValidationTiming
from interop.console_api import ManualCommand
from tests.test_interface_migration import TOP, command


class GatewayTimingTests(unittest.TestCase):
    def test_monotonic_duration_survives_wall_clock_change_and_is_frozen(self):
        timing = ValidationTiming('/api/sendTopGoal', '127.0.0.1')
        with patch('interop.gateway_timing.time.perf_counter_ns', side_effect=[1_000_000, 2_234_567]), \
             patch('interop.gateway_timing.time.time_ns', side_effect=[1_700_000_000_000_000_000, 1_699_999_999_000_000_000]):
            timing.body_received()
            result = timing.finish()
        self.assertEqual(result['parse_validate_ns'], 1_234_567)
        self.assertEqual(result['parse_validate_ms'], 1.234567)
        self.assertIs(timing.finish('invalid'), result)

    def test_top_timestamp_is_frozen_before_workbench_start(self):
        gateway = Gateway()
        timing = ValidationTiming('/api/sendTopGoal', '127.0.0.1')
        timing.body_received()
        def start(*args):
            self.assertEqual(timing.result['outcome'], 'valid')
            before = dict(timing.result)
            with patch('interop.gateway_timing.time.perf_counter_ns', return_value=10**30):
                self.assertEqual(timing.finish(), before)
            return dict(started=False)
        with patch.object(gateway, '_start_workbench', side_effect=start):
            gateway.handle_zkk_task(TOP, timing=timing)

    def test_command_timestamp_precedes_frame_generation_and_replanning(self):
        gateway = Gateway()
        gateway.link.register(car_id=101, robot_no=1, platform_class='UGV')
        timing = ValidationTiming('/api/sendCommand', '127.0.0.1')
        timing.body_received()
        original = ManualCommand.to_frames
        def frames(command, *args, **kwargs):
            self.assertEqual(timing.result['outcome'], 'valid')
            return original(command, *args, **kwargs)
        with patch.object(ManualCommand, 'to_frames', autospec=True, side_effect=frames):
            gateway.handle_zkk_command(command(), timing=timing)

    def test_http_success_rejection_and_busy_samples_are_separate(self):
        gateway = Gateway()
        service = GatewayService(gateway, host='127.0.0.1', ports=(0,)).start()
        port = service.servers[0].server_port
        self.addCleanup(service.stop)
        def send(value, path='/api/sendTopGoal'):
            client = HTTPConnection('127.0.0.1', port, timeout=30)
            try:
                client.request('POST',path,json.dumps(value).encode('utf-8'),{'Content-Type':'application/json'})
                response = client.getresponse()
                return response.status, json.loads(response.read())
            finally:
                client.close()
        status, result = send(TOP)
        self.assertEqual(status, 200)
        self.assertEqual(result['timing']['outcome'], 'valid')
        self.assertGreaterEqual(result['timing']['parse_validate_ns'], 0)
        self.assertTrue(result['timing']['body_received_at_utc'].endswith('Z'))
        status, rejected = send({})
        self.assertEqual(status, 400)
        self.assertEqual(rejected['timing']['outcome'], 'invalid')
        with gateway.request_lock:
            status, busy = send(TOP)
        self.assertEqual(status, 409)
        self.assertEqual(busy['timing']['outcome'], 'not_validated')
        self.assertIsNone(busy['timing']['parse_validate_ms'])
        ids = [r['timing']['request_id'] for r in (result,rejected,busy)]
        self.assertEqual(len(set(ids)), 3)
        gateway.link.register(car_id=101, robot_no=1, platform_class='UGV')
        status, manual = send(command(), '/api/sendCommand')
        self.assertEqual(status, 200)
        self.assertEqual(manual['timing']['outcome'], 'valid')
        self.assertEqual(manual['timing']['path'], '/api/sendCommand')

    def test_body_timestamp_waits_for_complete_body(self):
        service = GatewayService(Gateway(), host='127.0.0.1', ports=(0,)).start()
        self.addCleanup(service.stop)
        received = threading.Event()
        original = ValidationTiming.body_received
        def record(timing):
            original(timing)
            received.set()
        raw = json.dumps(TOP).encode('utf-8')
        header = b'POST /api/sendTopGoal HTTP/1.0\r\nContent-Length: %d\r\n\r\n' % len(raw)
        with patch.object(ValidationTiming, 'body_received', autospec=True, side_effect=record):
            with socket.create_connection(('127.0.0.1', service.servers[0].server_port), timeout=30) as client:
                client.sendall(header + raw[:1])
                self.assertFalse(received.wait(.05))
                client.sendall(raw[1:])
                self.assertTrue(received.wait(5))
                response = HTTPResponse(client)
                response.begin()
                value = json.loads(response.read())
                self.assertEqual(value['timing']['outcome'], 'valid')


if __name__ == '__main__':
    unittest.main()
