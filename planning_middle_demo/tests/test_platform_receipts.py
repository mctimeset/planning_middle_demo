"""Real TCP round trips, receipt identity, retries and coordinator boundaries."""

from contextlib import contextmanager
from copy import deepcopy
import json
from pathlib import Path
import socketserver
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from coordinator_v2 import CoordinatorV2
from platform_receipts import (PlatformAgent, ReceiptBridge,
                               TcpPlatformServer, TcpReceiptTransport,
                               encode_message, read_message, receipt_topics,
                               validate_receipt)
from interop.platform_receipts_ros2 import RosReceiptTransport, run_ros_agent
from run_platform_receipts import collect_receipts


def scenario():
    return json.loads((ROOT / 'config/platform_receipt_demo.json').read_text(encoding='utf-8'))


def planned_commands():
    core = CoordinatorV2(scenario(), run_id='receipt-test', motion='real', H=120)
    return core, core.step(0)


@contextmanager
def server_running(server):
    thread = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': 0.01}, daemon=True)
    thread.start()
    try:
        yield server.server_address
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


class ReceiptProtocolTests(unittest.TestCase):
    def test_receipt_is_correlated_and_retries_return_same_event(self):
        _, wires = planned_commands()
        wire = next(w for w in wires if w['command']['worker_id'] == 'rover_01')
        agent = PlatformAgent(1)
        reply = agent.receive(wire)
        self.assertEqual(validate_receipt(wire, reply)['message'], '收到')
        self.assertEqual(reply['feedback'], 1)
        self.assertFalse(reply['execution_confirmed'])
        self.assertEqual(agent.receive(deepcopy(wire)), reply)
        changed = deepcopy(wire)
        changed['command']['task']['work'] += 1
        with self.assertRaisesRegex(ValueError, '不同内容'):
            agent.receive(changed)

    def test_wrong_platform_and_malformed_identity_are_rejected(self):
        _, wires = planned_commands()
        wire = next(w for w in wires if w['command']['worker_id'] == 'rover_01')
        with self.assertRaisesRegex(ValueError, '平台编号不匹配'):
            PlatformAgent(2).receive(wire)
        for key, value in (('attempt', True), ('issued_sim_s', -1),
                           ('command_id', ''), ('action', 'unknown')):
            bad = deepcopy(wire)
            bad['command'][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                PlatformAgent(1).receive(bad)

    def test_forged_receipt_does_not_update_coordinator(self):
        core, wires = planned_commands()
        wire = wires[0]
        no = int(wire['command']['worker_id'].split('_')[1])
        receipt = PlatformAgent(no).receive(wire)
        for key, value in (('worker_id', 'rover_99'), ('run_id', 'other-run'),
                           ('attempt', True), ('feedback', True),
                           ('sim_s', 999), ('message', 'success'),
                           ('execution_confirmed', True)):
            fake = dict(receipt, **{key: value})
            transport = type('Fake', (), {'parallel': False,
                                          'exchange': lambda self, w: fake})()
            with self.subTest(key=key):
                result = ReceiptBridge(transport).dispatch(core, [wire], 0)[0]
                self.assertFalse(result['received'])
                self.assertFalse(result['feedback_applied'])
                self.assertIsNotNone(result['error'])
        self.assertFalse(core.seen)
        self.assertEqual(core.jobs['RECEIPT-DEMO'].status, 'assigned')

    def test_cancel_receipt_never_releases_original_command(self):
        core, wires = planned_commands()
        original = wires[0]
        wire = deepcopy(original)
        command = wire['command']
        command.update(action='cancel', target_command_id=command['command_id'],
                       command_id=command['command_id'] + ':cancel')
        agent = PlatformAgent(int(command['worker_id'].split('_')[1]))
        transport = type('Fake', (), {'parallel': False,
                                      'exchange': lambda self, w: agent.receive(w)})()
        result = ReceiptBridge(transport).dispatch(core, [wire], 0)[0]
        self.assertTrue(result['received'])
        self.assertFalse(result['feedback_applied'])
        self.assertIn(original['command']['command_id'], core.active)
        self.assertFalse(any(row['kind'] == 'feedback_applied' for row in core.audit))

    def test_reused_event_id_from_another_platform_is_not_confirmation(self):
        core, wires = planned_commands()
        agents = {p: PlatformAgent(p) for p in (1, 2)}

        def reply(wire):
            result = agents[int(wire['command']['worker_id'].split('_')[1])].receive(wire)
            result['event_id'] = 'forged-shared-event'
            return result

        transport = type('Fake', (), {'parallel': False, 'exchange': lambda self, w: reply(w)})()
        results = ReceiptBridge(transport).dispatch(core, wires, 0)
        self.assertTrue(results[0]['feedback_applied'])
        self.assertFalse(results[1]['feedback_applied'])
        self.assertTrue(results[1]['error'])

    def test_cache_is_bounded_and_topic_names_are_per_platform(self):
        _, wires = planned_commands()
        wire = next(w for w in wires if w['command']['worker_id'] == 'rover_01')
        agent = PlatformAgent(1, cache_size=1)
        agent.receive(wire)
        second = deepcopy(wire)
        second['command']['command_id'] += '-second'
        agent.receive(second)
        self.assertEqual(len(agent.receipts), 1)
        self.assertEqual(receipt_topics(1, '/container_07/'), (
            '/container_07/robot_001/task_command', '/container_07/robot_001/task_feedback'))
        self.assertNotEqual(receipt_topics(1), receipt_topics(2))


class TcpReceiptTests(unittest.TestCase):
    def test_no_dispatch_does_not_claim_communication_verified(self):
        data = scenario()
        data['jobs'][0]['need_payload'] = 1000
        report, audit, commands = collect_receipts(data, TcpReceiptTransport({}))
        self.assertEqual(commands, [])
        self.assertFalse(report['communication']['all_received'])
        self.assertEqual(report['communication']['received'], 0)

    def test_two_platforms_have_independent_real_tcp_receipts(self):
        first = TcpPlatformServer(('127.0.0.1', 0), PlatformAgent(1))
        second = TcpPlatformServer(('127.0.0.1', 0), PlatformAgent(2))
        with server_running(first) as one, server_running(second) as two:
            endpoints = {'rover_01': dict(host=one[0], port=one[1]),
                         'rover_02': dict(host=two[0], port=two[1])}
            report, audit, commands = collect_receipts(scenario(), TcpReceiptTransport(endpoints))
        self.assertEqual(len(commands), 2)
        self.assertTrue(report['communication']['all_received'])
        replies = [row['event'] for row in audit if row['kind'] == 'feedback_applied']
        self.assertEqual({e['worker_id'] for e in replies}, {'rover_01', 'rover_02'})
        self.assertTrue(all(e['status'] == 'accepted' and e['note'] == '收到' for e in replies))
        self.assertEqual(report['done'], 0)
        self.assertFalse(report['execution_verified'])
        self.assertEqual(report['jobs'][0]['progress'], 0)
        self.assertEqual(report['jobs'][0]['status'], 'running')

    def test_missing_endpoint_and_wrong_routing_are_not_confirmed(self):
        wrong = TcpPlatformServer(('127.0.0.1', 0), PlatformAgent(2))
        with server_running(wrong) as address:
            transport = TcpReceiptTransport({'rover_01': dict(host=address[0], port=address[1])}, retries=0)
            report, audit, _ = collect_receipts(scenario(), transport)
        self.assertEqual(report['communication']['received'], 0)
        self.assertFalse(report['communication']['all_received'])
        self.assertEqual(sum(row['kind'] == 'platform_receipt_missing' for row in audit), 2)
        self.assertFalse(any(row['kind'] == 'feedback_applied' for row in audit))

    def test_timeout_returns_missing_receipt(self):
        finished = threading.Event()

        class Silent(socketserver.StreamRequestHandler):
            def handle(self):
                self.rfile.readline()
                finished.wait(1)

        server = socketserver.ThreadingTCPServer(('127.0.0.1', 0), Silent)
        server.daemon_threads = True
        try:
            with server_running(server) as address:
                core, wires = planned_commands()
                wire = wires[0]
                transport = TcpReceiptTransport({wire['command']['worker_id']:
                    dict(host=address[0], port=address[1])}, timeout=0.03, retries=0)
                result = ReceiptBridge(transport).dispatch(core, [wire], 0)[0]
                self.assertFalse(result['received'])
                self.assertTrue(result['error'])
                self.assertFalse(core.seen)
        finally:
            finished.set()

    def test_lost_reply_retries_same_command_without_duplicate_receipt(self):
        agent = PlatformAgent(1)
        counts = []

        class DropFirst(socketserver.StreamRequestHandler):
            def handle(self):
                reply = agent.receive(read_message(self.rfile))
                counts.append(reply['event_id'])
                if len(counts) > 1:
                    self.wfile.write(encode_message(reply))

        server = socketserver.ThreadingTCPServer(('127.0.0.1', 0), DropFirst)
        with server_running(server) as address:
            _, wires = planned_commands()
            wire = next(w for w in wires if w['command']['worker_id'] == 'rover_01')
            transport = TcpReceiptTransport({'rover_01': dict(host=address[0], port=address[1])}, retries=1)
            # A closed connection is also a delivery failure and must be retried.
            reply = transport.exchange(wire)
        self.assertEqual(reply['message'], '收到')
        self.assertEqual(len(counts), 2)
        self.assertEqual(counts[0], counts[1])

    def test_actual_agent_processes_and_dispatch_cli_write_evidence(self):
        processes, endpoints = [], {}
        try:
            for no in (1, 2):
                process = subprocess.Popen([sys.executable, str(ROOT / 'platform_agent.py'),
                                            '--robot-no', str(no), '--port', '0'],
                                           stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                           text=True, encoding='utf-8')
                processes.append(process)
                ready = json.loads(process.stdout.readline())
                endpoints[ready['worker_id']] = dict(host=ready['host'], port=ready['port'])
            with tempfile.TemporaryDirectory() as temp:
                folder = Path(temp)
                registry = folder / 'endpoints.json'
                registry.write_text(json.dumps(endpoints), encoding='utf-8')
                out = folder / 'receipts'
                result = subprocess.run([sys.executable, str(ROOT / 'run_platform_receipts.py'),
                                         '--endpoints', str(registry), '--out', str(out)],
                                        capture_output=True, text=True, encoding='utf-8', timeout=20)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn('收到 2/2', result.stdout)
                report = json.loads((out / 'report.json').read_text(encoding='utf-8'))
                self.assertTrue(report['communication']['all_received'])
                self.assertFalse(report['all_succeeded'])
                self.assertEqual(len(json.loads((out / 'commands.json').read_text(encoding='utf-8'))), 2)
                self.assertIn('platform_receipt_received', (out / 'trace.jsonl').read_text(encoding='utf-8'))
                # A missing platform must also be visible in CLI status and exit code.
                registry.write_text('{}', encoding='utf-8')
                failed = subprocess.run([sys.executable, str(ROOT / 'run_platform_receipts.py'),
                                         '--endpoints', str(registry), '--out', str(folder / 'missing')],
                                        capture_output=True, text=True, encoding='utf-8', timeout=20)
                self.assertEqual(failed.returncode, 2, failed.stdout + failed.stderr)
                self.assertIn('收到 0/2', failed.stdout)
        finally:
            for process in processes:
                process.terminate()
                try:
                    process.communicate(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.communicate(timeout=5)


class FakeRosBus:
    """Exercise topic routing/discovery and callbacks without an installed ROS."""
    def __init__(self):
        self.callbacks = {}
        self.nodes = []
        self.initialized = False
        self.queued = []

    def init(self, args):
        self.initialized = True

    def ok(self):
        return self.initialized

    def shutdown(self):
        self.initialized = False

    def create_node(self, name):
        bus = self

        class Node:
            def create_publisher(self, message_type, topic, depth):
                class Publisher:
                    def get_subscription_count(self):
                        return len(bus.callbacks.get(topic, []))

                    def publish(self, message):
                        for callback in bus.callbacks.get(topic, []):
                            bus.queued.append((callback, message))
                return Publisher()

            def create_subscription(self, message_type, topic, callback, depth):
                bus.callbacks.setdefault(topic, []).append(callback)
                return topic, callback

            def destroy_subscription(self, subscription):
                topic, callback = subscription
                bus.callbacks[topic].remove(callback)

            def destroy_node(self):
                pass

            def get_logger(self):
                return self

            def info(self, message):
                pass

            def warning(self, message):
                pass

        node = Node()
        self.nodes.append(node)
        return node

    def spin_once(self, node, timeout_sec):
        if self.queued:
            callback, message = self.queued.pop(0)
            callback(message)

    def spin(self, node):
        # A foreground agent's spin is intercepted to run the bridge alongside it.
        self.on_spin()


class RosReceiptTests(unittest.TestCase):
    def test_ros_agent_and_bridge_route_json_and_preserve_receipt_semantics(self):
        bus = FakeRosBus()

        class String:
            data = ''

        modules = {'rclpy': bus, 'std_msgs': type('Messages', (), {})(),
                   'std_msgs.msg': type('Types', (), {'String': String})()}
        results = []

        def on_spin():
            transport = RosReceiptTransport([1], timeout=0.1, retries=0)
            try:
                core, wires = planned_commands()
                wire = next(w for w in wires if w['command']['worker_id'] == 'rover_01')
                results.extend(ReceiptBridge(transport).dispatch(core, [wire], 0))
                self.assertEqual(core.jobs['RECEIPT-DEMO'].progress, 0)
            finally:
                transport.close()

        bus.on_spin = on_spin
        with patch.dict(sys.modules, modules):
            run_ros_agent(PlatformAgent(1), 1)
        self.assertEqual(len(results), 1)
        self.assertTrue(results[0]['received'])
        self.assertTrue(results[0]['feedback_applied'])
        self.assertFalse(bus.initialized)


if __name__ == '__main__':
    unittest.main()
