"""Local TCP motion replay for an external visualization process."""
import json
import socket
import struct
import threading
import time
import uuid
from pathlib import Path
from .ue5_commands import UE5CommandSchedule, read_formation

DEFAULTS = {"host": "127.0.0.1", "port": 18770, "auto_publish": False}
PUBLISH_RATE_HZ = 2.0
COMMAND_TTL_MS = 1500

class UE5Publisher:
    def __init__(self, path):
        self.path = Path(path)
        self.lock = threading.RLock()
        self.config = dict(DEFAULTS)
        self.state = {"phase": "idle", "error": None, "run_id": None}
        self.cancel = threading.Event()
        self.worker = None
        if self.path.exists():
            try:
                self.config = self.validate(json.loads(self.path.read_text(encoding="utf-8")))
            except (ValueError, OSError, TypeError):
                self.state.update(phase="error", error="UE5 发布配置无效")

    @staticmethod
    def validate(config):
        if not isinstance(config, dict) or set(config) != set(DEFAULTS):
            raise ValueError("UE5 配置字段无效")
        if config["host"] != "127.0.0.1":
            raise ValueError("地址须为本机回环地址 127.0.0.1")
        if type(config["port"]) is not int or not 1 <= config["port"] <= 65535 or type(config["auto_publish"]) is not bool:
            raise ValueError("端口或自动发布配置无效")
        return dict(config)

    def snapshot(self):
        with self.lock:
            return {"config": dict(self.config), "status": dict(self.state)}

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
        if not (directory / "motion_commands.json").is_file():
            raise ValueError("运动指令文件尚未生成")
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise ValueError("UE5 发布正在进行")
            self.cancel = threading.Event()
            self.state = {"phase": "connecting", "error": None, "run_id": directory.name}
            self.worker = threading.Thread(target=self._run, args=(directory, dict(self.config), automatic, allow_pose_mismatch and not automatic), daemon=True)
            self.worker.start()
        return self.snapshot()

    @staticmethod
    def send(sock, message):
        payload = json.dumps(message, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
        if len(payload) > 1048576:
            raise ValueError("消息超过大小限制")
        sock.sendall(struct.pack("!I", len(payload)) + payload)

    @staticmethod
    def receive(sock):
        def exact(size):
            data = bytearray()
            while len(data) < size:
                part = sock.recv(size - len(data))
                if not part:
                    raise ConnectionError("UE5 连接已关闭")
                data.extend(part)
            return bytes(data)
        size = struct.unpack("!I", exact(4))[0]
        if not 0 < size <= 1048576:
            raise ValueError("响应长度无效")
        return json.loads(exact(size).decode("utf-8"))

    def _run(self, directory, config, automatic, allow_pose_mismatch=False):
        allow_pose_mismatch = allow_pose_mismatch and not automatic
        sock = None
        try:
            plan = json.loads((directory / "motion_commands.json").read_text(encoding="utf-8"))
            if plan.get("format") != "workbench-motion-replay/v1" or plan.get("summary", {}).get("status") != "complete":
                raise ValueError("需要完整的运动指令")
            scale = float(plan.get("summary", {}).get("recommended_time_scale", 1))
            converted = UE5CommandSchedule(plan, read_formation(directory), scale)
            schedule = converted.schedule
            session = uuid.uuid4().hex
            base = {"version": 1, "run_id": directory.name, "session_id": session}
            sock = socket.create_connection((config["host"], config["port"]), timeout=2)
            sock.settimeout(2)
            self.send(sock, dict(base, message_type="init", time_scale=scale, allow_pose_mismatch=allow_pose_mismatch, platforms=[{"robot_id": p["robot_id"], "initial_pose": p["initial_pose"]} for p in converted.identities.values()]))
            reply = self.receive(sock)
            if reply.get("version") != 1 or reply.get("message_type") != "ready" or reply.get("session_id") != session:
                raise ValueError("UE5 未确认场景和平台已就绪")
            if allow_pose_mismatch and reply.get("allow_pose_mismatch") is not True:
                raise ValueError("UE5 未确认允许从当前位姿开始，请更新接收端支持该选项")
            if not allow_pose_mismatch and reply.get("allow_pose_mismatch", False) is not False:
                raise ValueError("UE5 回复的初始位姿检查方式不匹配")
            with self.lock:
                self.state["phase"] = "publishing"
            start = time.monotonic()
            tick = 0
            seq = 0
            while not self.cancel.is_set():
                elapsed = time.monotonic() - start
                if elapsed >= schedule.duration:
                    break
                seq += 1
                commands = converted.commands_at(elapsed)
                self.send(sock, dict(base, message_type="motion", seq=seq, sent_unix_ms=time.time_ns()//1000000, playback_s=elapsed, ttl_ms=COMMAND_TTL_MS, frame="scene", commands=commands))
                tick = max(tick + 1, int(elapsed * PUBLISH_RATE_HZ) + 1)
                target = min(tick / PUBLISH_RATE_HZ, schedule.duration)
                if self.cancel.wait(max(0, target - (time.monotonic() - start))):
                    break
                if time.monotonic() - start - target > .25:
                    raise TimeoutError("运动发送超时，已停止回放")
            self.send(sock, dict(base, message_type="stop", seq=seq+1))
            with self.lock:
                self.state["phase"] = "stopped" if self.cancel.is_set() else "complete"
        except Exception as exc:
            with self.lock:
                self.state.update(phase="error", error=str(exc))
        finally:
            if sock:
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
