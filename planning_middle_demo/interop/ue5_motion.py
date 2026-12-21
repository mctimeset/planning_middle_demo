"""UDP/Protobuf motion publishing with platform feedback readiness."""
import json
import socket
import threading
import time
import uuid
from ipaddress import IPv4Address
from pathlib import Path
from .ue5_commands import UE5FileSchedule, FILENAME, GEAR_NEUTRAL, STICKS
from .ue5_udp import UE5UDPCodec, validate_pose

DEFAULTS = {"host": "192.1.0.33", "port": 20002, "local_port": 9999,
            "client_id": "NetMessage.client_id", "auto_publish": False,
            "platform_ids": {"101": 117}}
FEEDBACK_TIMEOUT_S = 3.0

class UE5Publisher:
    def __init__(self, path):
        self.path = Path(path)
        self.lock = threading.RLock()
        self.config = self.validate(DEFAULTS)
        self.state = {"phase": "idle", "error": None, "run_id": None}
        self.cancel = threading.Event()
        self.worker = None
        if self.path.exists():
            try:
                saved = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(saved, dict) and set(saved) == {"host", "port", "auto_publish"}:
                    # Retire TCP settings without overwriting historical configuration.
                    return
                else:
                    if isinstance(saved, dict) and set(saved) == set(DEFAULTS)-{'platform_ids'}:
                        saved = dict(saved, platform_ids={})
                    self.config = self.validate(saved)
            except (ValueError, OSError, TypeError):
                self.state.update(phase="error", error="UE5 发布配置无效")

    @staticmethod
    def validate(config):
        if not isinstance(config, dict) or set(config) != set(DEFAULTS):
            raise ValueError("UE5 配置字段无效")
        try:
            host = str(IPv4Address(config["host"]))
        except (ValueError, TypeError):
            raise ValueError("UE5地址必须为IPv4地址") from None
        for key in ("port", "local_port"):
            if type(config[key]) is not int or not 1 <= config[key] <= 65535:
                raise ValueError("UDP端口须为1—65535的整数")
        if type(config["auto_publish"]) is not bool:
            raise ValueError("自动发布选项须为布尔值")
        if not isinstance(config["client_id"], str) or not config["client_id"].strip() or len(config["client_id"]) > 128:
            raise ValueError("client_id须为1—128个字符")
        if host == "127.0.0.1" and config["port"] == config["local_port"]:
            raise ValueError("本机收发端口须不同")
        mapping = config['platform_ids']
        if not isinstance(mapping, dict):
            raise ValueError('UE5编号映射必须为JSON对象')
        for source, target in mapping.items():
            if not isinstance(source, str) or not source.isascii() or not source.isdecimal() or str(int(source)) != source or int(source) <= 0:
                raise ValueError('编号映射的键须为项目对外编号字符串')
            if type(target) is not int or not 1 <= target <= 2147483647:
                raise ValueError('UE5编号须为正int32')
        if len(set(mapping.values())) != len(mapping):
            raise ValueError('多个项目平台不能映射到同一UE5编号')
        return dict(config, platform_ids=dict(mapping))

    def snapshot(self):
        with self.lock:
            return {"config": dict(self.config, platform_ids=dict(self.config['platform_ids'])), "status": dict(self.state)}

    def save(self, config):
        config = self.validate(config)
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise ValueError("请先停止发布")
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temp = self.path.with_name(self.path.name + "." + uuid.uuid4().hex + ".tmp")
            try:
                temp.write_text(json.dumps(config, ensure_ascii=False), encoding="utf-8")
                temp.replace(self.path)
            finally:
                temp.unlink(missing_ok=True)
            self.config = config
        return self.snapshot()

    def start(self, directory, automatic=False, allow_pose_mismatch=False):
        if type(allow_pose_mismatch) is not bool:
            raise ValueError("位姿差异选项必须是布尔值")
        directory = Path(directory)
        report = directory / 'report.json'
        if report.is_file() and json.loads(report.read_text(encoding='utf-8')).get('dual_team'):
            raise ValueError('双边演示仅在本地仿真中运行')
        if not (directory / FILENAME).is_file():
            raise ValueError("UE5运动指令文件尚未生成，请先用最新代码生成运行")
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise ValueError("UE5 发布正在进行")
            self.cancel = threading.Event()
            self.state = {"phase": "connecting", "error": None, "run_id": directory.name}
            self.worker = threading.Thread(target=self._run, args=(directory, dict(self.config), automatic, allow_pose_mismatch and not automatic), daemon=True)
            self.worker.start()
        return self.snapshot()

    def _run(self, directory, config, automatic, allow_pose_mismatch=False):
        allow_pose_mismatch = allow_pose_mismatch and not automatic
        sock = None
        last_commands = {}
        states = {}
        codec = None
        target = (config['host'], config['port'])
        try:
            plan = json.loads((directory / FILENAME).read_text(encoding="utf-8"))
            schedule = UE5FileSchedule(plan)
            codec = UE5UDPCodec()
            identities = list(schedule.platforms.values())
            wire_ids = {v['robot_id']: v.get('ue5_car_id', config['platform_ids'].get(str(v['robot_id']), v['robot_id'])) for v in identities}
            if len(set(wire_ids.values())) != len(wire_ids):
                raise ValueError('UE5编号映射与未映射平台发生重复，请检查全部参与平台')
            def wire_command(command):
                result = dict(command)
                field = 'CarlD' if 'CarlD' in result else 'CarID'
                result[field] = wire_ids[result[field]]
                return result
            # Validate all command variants against the supplied schema before UDP sends.
            for _, commands in schedule.frames:
                for command in commands:
                    codec.pack(wire_command(command), config['client_id'])
            expected = {wire_ids[v['robot_id']]: v for v in identities}
            if not expected:
                raise ValueError('当前运行没有可发布平台')
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(('0.0.0.0', config['local_port']))
            sock.settimeout(.01)
            with self.lock:
                self.state.update(phase='waiting_feedback', sent=0, received=0,
                                  platform_ids={str(k): v for k, v in wire_ids.items()})

            def receive():
                try:
                    data, source = sock.recvfrom(65535)
                except socket.timeout:
                    return
                if source[0] != config['host']:
                    return
                try:
                    messages = codec.unpack(data)
                except ValueError:
                    return
                now = time.monotonic()
                for state in messages:
                    number = state.get('CarID', state.get('CarlD'))
                    if number not in expected:
                        continue
                    kind = expected[number]['platform_class']
                    family = 'ground' if kind in ('UGV', 'TANK') else 'air'
                    if state.get('_family') != family:
                        continue
                    states[number] = (now, state)
                    with self.lock:
                        self.state['received'] += 1

            deadline = time.monotonic() + FEEDBACK_TIMEOUT_S
            while not self.cancel.is_set():
                if len(states) == len(expected):
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError('等待UE5平台反馈超时，缺少UE5编号：'+','.join(str(n) for n in expected if n not in states)+'；请核对编号映射和反馈端口')
                receive()
            if self.cancel.is_set():
                with self.lock:
                    self.state['phase'] = 'stopped'
                return
            for number, identity in expected.items():
                validate_pose(states[number][1], identity['initial_pose'], allow_pose_mismatch)
            with self.lock:
                self.state['phase'] = 'publishing'
            start = time.monotonic()
            oldest = min(stamp for stamp, _ in states.values())
            for at, commands in schedule.frames:
                until = start+at
                while not self.cancel.is_set() and time.monotonic() < until:
                    receive()
                    if time.monotonic() - oldest > FEEDBACK_TIMEOUT_S:
                        oldest = min(stamp for stamp, _ in states.values())
                        if time.monotonic() - oldest > FEEDBACK_TIMEOUT_S:
                            raise TimeoutError('UE5平台反馈中断，已结束指令发布')
                if self.cancel.is_set():
                    break
                now = time.monotonic()
                if now-until > .25:
                    raise TimeoutError('运动发送调度超时，已停止发布')
                if any(now-stamp > FEEDBACK_TIMEOUT_S for stamp, _ in states.values()):
                    raise TimeoutError('UE5平台反馈中断，已结束指令发布')
                for command in map(wire_command, commands):
                    if self.cancel.is_set():
                        break
                    number = command.get('CarlD', command.get('CarID'))
                    counter = states[number][1].get('FrameCounter')
                    sock.sendto(codec.pack(command, config['client_id'], counter), target)
                    last_commands[number] = command
                    with self.lock:
                        self.state['sent'] += 1
                with self.lock:
                    self.state['playback_s'] = at
            with self.lock:
                self.state['phase'] = 'stopped' if self.cancel.is_set() else 'complete'
        except Exception as exc:
            with self.lock:
                self.state.update(phase="error", error=str(exc))
        finally:
            if sock is not None:
                # UDP has no delivery acknowledgement; zero-speed packets are best effort.
                for command in (last_commands.values() if self.cancel.is_set() or self.state['phase']=='error' else []):
                    stopped = dict(command)
                    number = stopped.get('CarlD', stopped.get('CarID'))
                    if 'CarlD' in stopped:
                        stopped.update(MoveSpeed=0.0, GearOrControl=GEAR_NEUTRAL)
                    elif stopped.get('Throttle') is not None:
                        stopped.update(dict.fromkeys(STICKS, 0.0))
                    else:
                        stopped.update(Speed=0.0, IsBack=False)
                        point = states[number][1].get('Coordinate') or {}
                        if all(k in point for k in 'xyz'):
                            # Coordinate is already in UE centimetres.
                            stopped.update(MoveTags=[{k:point[k] for k in 'xyz'}], SetHight=point['z'])
                        else:
                            stopped['MoveTags'] = stopped['MoveTags'][:1]
                            stopped['SetHight'] = stopped['MoveTags'][0]['z']
                    try:
                        sock.sendto(codec.pack(stopped, config['client_id'], states[number][1].get('FrameCounter')), target)
                    except Exception:
                        pass
                sock.close()

    def stop(self):
        self.cancel.set()
        return self.snapshot()

    def watch(self, process, directory, succeeded):
        def wait():
            if process.wait() == 0 and succeeded() and self.snapshot()["config"]["auto_publish"]:
                try:
                    self.start(directory, automatic=True)
                except (ValueError, OSError) as exc:
                    with self.lock:
                        self.state.update(phase="error", error=str(exc))
        threading.Thread(target=wait, daemon=True).start()

    def close(self):
        self.cancel.set()
        if self.worker:
            self.worker.join(timeout=3)
