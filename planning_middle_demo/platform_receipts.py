"""Per-platform command receipts over TCP or ROS 2; no execution is inferred."""

from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
import json
import math
import socket
import socketserver
import threading
import uuid

from contracts_v2 import PROTOCOL_V2
import fleet

MAX_MESSAGE_BYTES = 1024 * 1024


def encode_message(value):
    data = (json.dumps(value, ensure_ascii=False, allow_nan=False) + '\n').encode('utf-8')
    if len(data) > MAX_MESSAGE_BYTES:
        raise ValueError('通信消息超过 1 MiB')
    return data


def read_message(stream):
    data = stream.readline(MAX_MESSAGE_BYTES + 1)
    if not data:
        raise EOFError('连接已关闭，未收到回执')
    if len(data) > MAX_MESSAGE_BYTES or not data.endswith(b'\n'):
        raise ValueError('通信消息为空、过长或缺少换行结束符')
    value = json.loads(data.decode('utf-8'))
    if not isinstance(value, dict):
        raise ValueError('通信消息必须是 JSON 对象')
    return value


def validate_command(wire, worker_id=None):
    if not isinstance(wire, dict) or wire.get('protocol') != PROTOCOL_V2:
        raise ValueError('指令协议不匹配')
    if not isinstance(wire.get('run_id'), str) or not wire['run_id']:
        raise ValueError('缺少 run_id')
    command = wire.get('command')
    if not isinstance(command, dict):
        raise ValueError('缺少 command 对象')
    for key in ('command_id', 'job_id', 'worker_id'):
        if not isinstance(command.get(key), str) or not command[key]:
            raise ValueError('缺少指令标识 ' + key)
    if worker_id is not None and command['worker_id'] != worker_id:
        raise ValueError('平台编号不匹配：本端为 ' + worker_id)
    if type(command.get('attempt')) is not int or command['attempt'] < 1:
        raise ValueError('attempt 必须是正整数')
    if type(command.get('issued_sim_s')) is not int or command['issued_sim_s'] < 0:
        raise ValueError('issued_sim_s 必须是非负整数')
    if command.get('action') not in ('start', 'cancel'):
        raise ValueError('仅支持 start/cancel 指令')
    if command['action'] == 'cancel' and not command.get('target_command_id'):
        raise ValueError('取消指令缺少 target_command_id')
    return command


class PlatformAgent:
    """Receive commands for exactly one platform and return a correlated receipt.

    The bounded cache makes retries idempotent within this process lifetime.
    This agent neither moves a platform nor acknowledges actual cancellation.
    """

    def __init__(self, robot_no, cache_size=4096):
        fleet.kind_of(robot_no)
        if type(cache_size) is not int or cache_size < 1:
            raise ValueError('cache_size 必须是正整数')
        self.worker_id = fleet.pid_of(robot_no)
        self.cache_size = cache_size
        self.receipts = OrderedDict()
        self.lock = threading.Lock()

    def receive(self, wire):
        command = validate_command(wire, self.worker_id)
        signature = json.dumps(wire, sort_keys=True, ensure_ascii=False, allow_nan=False)
        key = (wire['run_id'], command['command_id'])
        with self.lock:
            if key in self.receipts:
                previous, receipt = self.receipts[key]
                if previous != signature:
                    raise ValueError('同一指令编号对应不同内容')
                self.receipts.move_to_end(key)
                return dict(receipt)
            receipt = dict(
                protocol=PROTOCOL_V2, kind='command_receipt', run_id=wire['run_id'],
                event_id='platform:' + uuid.uuid4().hex,
                command_id=command['command_id'], job_id=command['job_id'],
                worker_id=self.worker_id, attempt=command['attempt'],
                action=command['action'], sim_s=command['issued_sim_s'],
                feedback=1, message='收到', source='platform_agent',
                execution_confirmed=False,
            )
            self.receipts[key] = (signature, receipt)
            if len(self.receipts) > self.cache_size:
                self.receipts.popitem(last=False)
            return dict(receipt)


class TcpPlatformServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address, agent, timeout=3.0):
        self.agent = agent
        self.message_timeout = timeout
        super().__init__(address, _PlatformHandler)


class _PlatformHandler(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(self.server.message_timeout)
        try:
            reply = self.server.agent.receive(read_message(self.rfile))
        except (ValueError, KeyError, TypeError, OSError, EOFError) as exc:
            reply = dict(kind='command_rejected', message=str(exc))
        try:
            self.wfile.write(encode_message(reply))
            self.wfile.flush()
        except OSError:
            pass  # Sender may retry; the agent retains the same receipt ID.


def communication_options(timeout, retries):
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout 必须是大于 0 的有限秒数')
    if type(retries) is not int or not 0 <= retries <= 10:
        raise ValueError('retries 必须为 0 到 10 的整数')


class TcpReceiptTransport:
    parallel = True

    def __init__(self, endpoints, timeout=3.0, retries=1):
        communication_options(timeout, retries)
        if not isinstance(endpoints, dict):
            raise ValueError('平台地址表必须是对象')
        self.endpoints = {}
        for worker_id, endpoint in endpoints.items():
            if not isinstance(endpoint, dict):
                raise ValueError('平台地址必须含 host 和 port：' + str(worker_id))
            host, port = endpoint.get('host'), endpoint.get('port')
            if not isinstance(host, str) or not host or type(port) is not int or not 1 <= port <= 65535:
                raise ValueError('平台地址无效：' + str(worker_id))
            self.endpoints[worker_id] = (host, port)
        self.timeout, self.retries = timeout, retries

    def exchange(self, wire):
        command = validate_command(wire)
        address = self.endpoints.get(command['worker_id'])
        if address is None:
            raise ValueError('未配置平台地址：' + command['worker_id'])
        data = encode_message(wire)
        for attempt in range(self.retries + 1):
            try:
                with socket.create_connection(address, self.timeout) as connection:
                    connection.settimeout(self.timeout)
                    connection.sendall(data)
                    with connection.makefile('rb') as stream:
                        return read_message(stream)
            except (OSError, EOFError):
                if attempt == self.retries:
                    raise

    def close(self):
        pass


def receipt_topics(robot_no, namespace=None):
    fleet.kind_of(robot_no)
    namespace = fleet.CONTAINER_NAME if namespace is None else namespace.strip('/')
    prefix = '/' + '/'.join(p for p in (namespace, fleet.robot_name(robot_no)) if p)
    return prefix + '/task_command', prefix + '/task_feedback'


def validate_receipt(wire, reply):
    command = validate_command(wire)
    if not isinstance(reply, dict) or reply.get('kind') != 'command_receipt':
        raise ValueError('平台未返回有效回执：' + str(reply))
    expected = dict(protocol=PROTOCOL_V2, run_id=wire['run_id'],
                    command_id=command['command_id'], job_id=command['job_id'],
                    worker_id=command['worker_id'], attempt=command['attempt'],
                    action=command['action'], sim_s=command['issued_sim_s'])
    for key, value in expected.items():
        if type(reply.get(key)) is not type(value) or reply[key] != value:
            raise ValueError('回执标识不匹配：' + key)
    if (type(reply.get('feedback')) is not int or reply['feedback'] != 1
            or reply.get('message') != '收到'
            or reply.get('execution_confirmed') is not False
            or not isinstance(reply.get('event_id'), str) or not reply['event_id']):
        raise ValueError('回执缺少事件编号或“收到”标记')
    return reply


class ReceiptBridge:
    """Deliver each command and apply only verified start receipts to the core."""

    def __init__(self, transport):
        self.transport = transport

    def dispatch(self, core, messages, now):
        def exchange(wire):
            try:
                return validate_receipt(wire, self.transport.exchange(wire)), None
            except (ValueError, KeyError, TypeError, OSError, EOFError) as exc:
                return None, str(exc)

        if self.transport.parallel and messages:
            with ThreadPoolExecutor(max_workers=min(16, len(messages))) as executor:
                replies = list(executor.map(exchange, messages))
        else:
            replies = [exchange(wire) for wire in messages]
        results = []
        for wire, (reply, error) in zip(messages, replies):
            command = wire['command']
            result = dict(worker_id=command['worker_id'], command_id=command['command_id'],
                          received=reply is not None, feedback_applied=False,
                          message=reply['message'] if reply else '未收到', error=error)
            if reply:
                core.record('platform_receipt_received', receipt=reply)
                # Receiving cancel is not proof of stopping. Never release its target.
                if command['action'] == 'start':
                    event = {key: reply[key] for key in (
                        'protocol', 'run_id', 'event_id', 'command_id', 'job_id',
                        'worker_id', 'attempt', 'sim_s')}
                    event.update(status='accepted',
                                 progress=core.cmd_progress.get(command['command_id'], 0.0),
                                 phase='received', note='收到', feedback=1,
                                 source=reply.get('source', 'platform_agent'))
                    result['feedback_applied'] = core.receive(event, now)
                    if not result['feedback_applied']:
                        previous = next((row['event'] for row in reversed(core.audit)
                                         if row['kind'] == 'feedback_applied'
                                         and row['event'].get('event_id') == event['event_id']), None)
                        same_receipt = previous is not None and all(
                            previous.get(key) == event[key] for key in (
                                'protocol', 'run_id', 'command_id', 'job_id', 'worker_id', 'attempt'))
                        if not same_receipt:
                            result['error'] = '回执已收到，协调器未采纳（见 trace.jsonl）'
            else:
                core.record('platform_receipt_missing', worker_id=command['worker_id'],
                            command_id=command['command_id'], reason=error)
            results.append(result)
        return results
