"""Independent TCP JSON-line pose recorder; never updates planning/task state."""
from copy import deepcopy
from contextlib import ExitStack
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import socket
import threading
import time
import uuid
from .gazebo_timing import pose_record, POSE_FILE as POSE_TIMING_FILE

POSE_FILE = 'gazebo_poses.jsonl'
SESSION_FILE = 'gazebo_pose_sessions.jsonl'
STATUS_FILE = 'gazebo_pose_status.json'
ACTIVE = {'connecting', 'connected', 'recording', 'reconnecting', 'stopping'}
MAX_LINE = 1024 * 1024


def utc():
    return datetime.now(timezone.utc).isoformat()


def decode_pose(line):
    def reject_constant(value):
        raise ValueError('JSON含非有限数值：' + value)
    value = json.loads(line, parse_constant=reject_constant)
    if not isinstance(value, dict) or not re.fullmatch(r'robot_[0-9]{3}', str(value.get('robot_name', ''))):
        raise ValueError('robot_name无效')
    sec, nsec = value.get('sim_sec'), value.get('sim_nanosec')
    if type(sec) is not int or type(nsec) is not int or sec < 0 or not 0 <= nsec < 10**9:
        raise ValueError('仿真时间字段无效')
    for key, axes in [('position', 'xyz'), ('quaternion', 'xyzw')]:
        vector = value.get(key)
        if isinstance(vector, dict):
            values = [vector.get(axis) for axis in axes]
        elif isinstance(vector, list) and len(vector) == len(axes):
            values = vector
        else:
            raise ValueError(key + '格式无效')
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
            raise ValueError(key + '需为有限数值')
    return value, sec + nsec / 1e9


class JsonLines:
    def __init__(self):
        self.buffer = bytearray()
        self.discarding = False

    def feed(self, chunk):
        """Yield complete byte lines; drop oversized frames until the next newline."""
        self.buffer.extend(chunk)
        while True:
            index = self.buffer.find(b'\n')
            if index < 0:
                if len(self.buffer) > MAX_LINE:
                    self.buffer.clear()
                    if not self.discarding:
                        yield None
                    self.discarding = True
                return
            line = bytes(self.buffer[:index])
            del self.buffer[:index + 1]
            if self.discarding:
                self.discarding = False
                continue
            if len(line) > MAX_LINE:
                yield None
            elif line.strip():
                yield line


class PoseCapture:
    def __init__(self):
        self.lock = threading.RLock()
        self.state = dict(phase='idle', run_id=None, capture_id=None, saved=0, error=None)
        self.cancel = threading.Event()
        self.worker = None
        self.connection = None

    def snapshot(self):
        with self.lock:
            return deepcopy(self.state)

    def start(self, directory, *, host, port, instance, container, robots, timing_enabled=True):
        directory = Path(directory).resolve()
        if not directory.is_dir():
            raise ValueError('对应运行结果目录不存在，请重新选择运行')
        robots = sorted(set(robots))
        if not robots:
            raise ValueError('本轮没有可关联的模型编号')
        endpoint = dict(host=host, port=port, instance=instance, container=container)
        with self.lock:
            if self.worker is not None and self.worker.is_alive() and self.state['phase'] not in ACTIVE:
                raise ValueError('上一轮位姿采集正在收尾，请稍后重试')
            if self.state['phase'] in ACTIVE:
                if (self.state.get('directory') == str(directory.resolve())
                        and self.state.get('endpoint') == endpoint and self.state.get('robots') == robots):
                    return self.snapshot()
                raise ValueError('已有其它运行或目标的位姿采集，请先停止采集')
            self.cancel = threading.Event()
            self.state = dict(phase='connecting', run_id=directory.name,
                directory=str(directory.resolve()), capture_id=uuid.uuid4().hex,
                endpoint=endpoint, robots=robots, started_utc=utc(), ended_utc=None,
                received=0, saved=0, filtered=0, invalid=0, connections=0,
                clock_resets=0, last_sim_s=None, last_received_utc=None, error=None,
                timing_enabled=timing_enabled, timing_saved=0, timing_error=None, last_upstream_ms=None,
                files=[POSE_FILE, SESSION_FILE, STATUS_FILE] + ([POSE_TIMING_FILE] if timing_enabled else []))
            self.worker = threading.Thread(target=self._run, args=(directory,), daemon=True)
            self.worker.start()
            return self.snapshot()

    def _save_status(self, directory):
        temp = directory / (STATUS_FILE + '.' + uuid.uuid4().hex + '.tmp')
        try:
            temp.write_text(json.dumps(self.snapshot(), ensure_ascii=False, allow_nan=False, indent=2), encoding='utf-8')
            temp.replace(directory / STATUS_FILE)
        finally:
            temp.unlink(missing_ok=True)

    def _run(self, directory):
        status = self.snapshot()
        endpoint, robots = status['endpoint'], set(status['robots'])
        metadata = {key: status[key] for key in ('run_id', 'capture_id', 'endpoint')}
        last_times = {}
        failure = None
        try:
            directory.mkdir(parents=True, exist_ok=True)
            with ExitStack() as stack, (directory / SESSION_FILE).open('a', encoding='utf-8') as sessions, \
                 (directory / POSE_FILE).open('a', encoding='utf-8') as output:
                timing_output = None
                if status.get('timing_enabled'):
                    try:
                        timing_output = stack.enter_context((directory / POSE_TIMING_FILE).open('a', encoding='utf-8'))
                    except OSError as exc:
                        with self.lock:
                            self.state['timing_error'] = str(exc)
                sessions.write(json.dumps(dict(event='started', **status), ensure_ascii=False) + '\n')
                sessions.flush()
                last_flush = time.monotonic()
                first_record = True
                delay = 1.0
                try:
                    while not self.cancel.is_set():
                        try:
                            with self.lock:
                                self.state['phase'] = 'connecting' if not self.state['connections'] else 'reconnecting'
                            self._save_status(directory)
                            connection = socket.create_connection((endpoint['host'], endpoint['port']), timeout=3)
                        except OSError as exc:
                            with self.lock:
                                self.state.update(phase='reconnecting', error=str(exc))
                            self._save_status(directory)
                            if self.cancel.wait(delay):
                                break
                            delay = min(5., delay * 2)
                            continue
                        with self.lock:
                            self.connection = connection
                            self.state['connections'] += 1
                            self.state.update(phase='connected', error=None)
                        delay = 1.
                        framing = JsonLines()
                        try:
                            connection.settimeout(.5)
                            while not self.cancel.is_set():
                                try:
                                    chunk = connection.recv(65536)
                                except socket.timeout:
                                    chunk = None
                                except OSError as exc:
                                    with self.lock:
                                        if not self.cancel.is_set():
                                            self.state['error'] = str(exc)
                                    break
                                if chunk == b'':
                                    with self.lock:
                                        if not self.cancel.is_set():
                                            self.state['error'] = 'TCP连接已断开，等待重连'
                                            if framing.buffer:
                                                self.state['invalid'] += 1
                                    break
                                for line in framing.feed(chunk) if chunk else ():
                                    with self.lock:
                                        self.state['received'] += 1
                                    try:
                                        if line is None:
                                            raise ValueError('单条位姿消息超过1 MiB')
                                        pose, sim_s = decode_pose(line)
                                    except (ValueError, UnicodeError, OverflowError) as exc:
                                        with self.lock:
                                            self.state['invalid'] += 1
                                            self.state['error'] = '跳过无效消息：' + str(exc)
                                        continue
                                    robot = pose['robot_name']
                                    if robot not in robots:
                                        with self.lock:
                                            self.state['filtered'] += 1
                                        continue
                                    received = utc()
                                    record = dict(**metadata, received_utc=received, sim_s=sim_s, pose=pose)
                                    output.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + '\n')
                                    if timing_output is not None:
                                        try:
                                            measured = pose_record(record)
                                            timing_output.write(json.dumps(measured, ensure_ascii=False, allow_nan=False) + '\n')
                                            with self.lock:
                                                self.state['timing_saved'] += 1
                                                self.state['last_upstream_ms'] = measured['upstream_ms'] if measured['status']=='ok' else None
                                        except (OSError, ValueError, TypeError) as exc:
                                            with self.lock:
                                                self.state['timing_error'] = str(exc)
                                            timing_output = None
                                    if first_record:
                                        output.flush()
                                        if timing_output is not None:
                                            timing_output.flush()
                                        first_record = False
                                    with self.lock:
                                        if robot in last_times and sim_s < last_times[robot]:
                                            self.state['clock_resets'] += 1
                                        self.state.update(phase='recording', last_sim_s=sim_s, last_received_utc=received)
                                        self.state['saved'] += 1
                                    last_times[robot] = sim_s
                                if time.monotonic() - last_flush >= 1.:
                                    output.flush()
                                    if timing_output is not None:
                                        timing_output.flush()
                                    self._save_status(directory)
                                    last_flush = time.monotonic()
                        finally:
                            connection.close()
                            with self.lock:
                                self.connection = None
                        output.flush()
                        self._save_status(directory)
                        if self.cancel.wait(delay):
                            break
                except Exception as exc:
                    failure = str(exc)
                finally:
                    output.flush()
                    with self.lock:
                        self.state.update(phase='error' if failure else 'stopping', ended_utc=utc())
                        if failure:
                            self.state['error'] = failure
                    ending = self.snapshot()
                    ending['phase'] = 'error' if failure else 'stopped'
                    sessions.write(json.dumps(dict(event='ended', **ending), ensure_ascii=False) + '\n')
                    sessions.flush()
        except Exception as exc:
            failure = str(exc)
        finally:
            # Keep the session active until its final files are written.
            with self.lock:
                self.state.update(phase='error' if failure else 'stopping', ended_utc=utc())
                if failure:
                    self.state['error'] = failure
            try:
                final = self.snapshot()
                final['phase'] = 'error' if failure else 'stopped'
                temp = directory / (STATUS_FILE + '.' + uuid.uuid4().hex + '.tmp')
                try:
                    temp.write_text(json.dumps(final, ensure_ascii=False, indent=2), encoding='utf-8')
                    temp.replace(directory / STATUS_FILE)
                finally:
                    temp.unlink(missing_ok=True)
            except OSError as exc:
                failure = '位姿归档写入失败：' + str(exc)
            with self.lock:
                self.state.update(phase='error' if failure else 'stopped')
                if failure:
                    self.state['error'] = failure

    def stop(self, capture_id=None, wait=False):
        with self.lock:
            if capture_id is not None and capture_id != self.state['capture_id']:
                return self.snapshot()
            if self.state['phase'] not in ACTIVE:
                return self.snapshot()
            self.cancel.set()
            self.state['phase'] = 'stopping'
            connection = self.connection
            worker = self.worker
        if connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if wait and worker is not None and worker is not threading.current_thread():
            worker.join(timeout=4)
        return self.snapshot()
