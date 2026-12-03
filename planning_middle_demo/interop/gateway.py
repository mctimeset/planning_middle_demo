# -*- coding: utf-8 -*-
"""平台/导控接口网关（标准库 http.server，无第三方依赖）。

把 11_safe 的四个 HTTP 接口和 22_need 的六类平台消息放在本地网关上，
便于没有工作台/ROS 环境时单独联调。对外地址按对接要求：

    POST /api/sendTopGoal     顶级任务下发（11_safe §1，默认端口 8075）
    POST /api/sendCommand     人工 ZKK 命令下发（11_safe §2，默认端口 50000）
    GET  /api/zkk/command     概要信息请求（11_safe §3）
    GET  /api/zkk/normal      详细信息请求（11_safe §4）

    POST /api/link/message    接收 UploadCarlnfo / UploadUAVInfo / UpHit / UpEnd
    GET  /api/link/outbox     拉取待下发的 A2U / A2UAV
    GET  /api/link/state      当前平台状态快照
    GET  /health              存活检查

旧路径 `/api/zkk/task`、`/api/zkk/command` 保留为兼容别名；两个端口共用
同一个 Gateway 实例，顶级任务写入的对局/任务状态可被命令端口直接使用。

这是**本地接口联调工具**，不是已完成的战场网络接入：默认只绑定
127.0.0.1，没有鉴权、重传、TLS 或时钟同步；真实部署需由接入方补齐。

启动示例（在 planning_middle_demo 目录下，默认同时监听 8075 和 50000）：

    python -m interop.gateway --formation interop/scenarios/area_patrol.formation.json \
        --battle-id 1753071234 --team-id 1

也可以只加载配置，或退回单端口兼容模式：

    python -m interop.gateway --config config/platform_link.json
    python -m interop.gateway --config config/platform_link.json --port 8770
"""

from __future__ import annotations

import argparse
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, Optional, Tuple
from urllib.error import HTTPError
from urllib.parse import parse_qs, urlparse
from urllib.request import Request, urlopen

from .console_api import (TopTask, build_detail, build_summary,
                          error_payload, parse_manual_command,
                          parse_top_task, success_payload)
from .errors import WireError
from .platform_protocol import PlatformLink, PlatformLinkConfig

MAX_BODY = 1 << 20
DEFAULT_TOP_PORT = 8075
DEFAULT_COMMAND_PORT = 50000
TOP_GOAL_PATHS = ("/api/zkk/task", "/api/sendTopGoal")
COMMAND_PATHS = ("/api/zkk/command", "/api/sendCommand")


class Gateway:
    """无网络依赖的业务处理核，HTTP 层只做 JSON/查询串适配。"""

    def __init__(self, link: Optional[PlatformLink] = None, *,
                 formation: Optional[Any] = None,
                 config: Optional[Any] = None,
                 battle_id: Optional[str] = None,
                 team_id: Optional[int] = None,
                 workbench_url: Optional[str] = None):
        if link is not None:
            self.link = link
        elif formation is not None:
            self.link = PlatformLink.from_formation(
                formation, config=config, battle_id=battle_id, team_id=team_id)
        else:
            self.link = PlatformLink(config=config, battle_id=battle_id,
                                     team_id=team_id)
        self.formation = formation
        self.top_task: Optional[TopTask] = None
        self.message: Optional[Dict[str, Any]] = None
        # 本地工作台地址；收到顶级任务后自动 POST /api/zkk/task 新建演示。
        self.workbench_url = (workbench_url or "").rstrip("/")

    # ---------------- 11_safe ----------------
    def handle_zkk_task(self, payload: Any) -> Dict[str, Any]:
        top = parse_top_task(payload, self.link.config)
        from .workbench_defaults import load_defaults
        from .urban_maps import _map_items, MAP_IDS
        from map_coordinates import validate_message
        defaults=load_defaults()
        options=payload.get("demo_options",{}) if isinstance(payload,dict) else {}
        if not isinstance(options,dict) or options.get('map_id',defaults['default_map']) not in MAP_IDS:
            raise WireError('demo_options.map_id 必须选择已登记的米制地图')
        validate_message(top.to_message(self.link.config),_map_items(options.get("map_id",defaults["default_map"]))["bounds"])
        message = top.to_message(self.link.config)
        if self.formation is not None:
            # 只做 4.1 契约校验；校验失败不写状态，避免坏任务覆盖当前对局。
            from .message import parse_message
            parse_message(message, self.formation)
        self.top_task = top
        self.message = message
        self.link.set_top_task(top)
        task = message["tasks"][0]
        auto_run = self._start_workbench(top, payload)
        if auto_run.get('started') and isinstance(auto_run.get('formation'),dict):
            self.formation=auto_run['formation']
            self.link=PlatformLink.from_formation(self.formation,config=self.link.config,battle_id=top.battle_id,team_id=top.team_id)
            self.link.set_top_task(top)
        if auto_run.get('started') and isinstance(auto_run.get('message'), dict):
            message = self.message = auto_run['message']
            task = message['tasks'][0]
        return success_payload(data={
            "battle_id": top.battle_id,
            "team_id": top.team_id,
            "goal_id": top.goal_id,
            "goal_type": top.goal_type,
            "goal_name": top.goal_name,
            "task_type": task["task_type"],
            "message_id": message["message_id"],
            "message": message,
            "auto_run": auto_run,
        })

    def _start_workbench(self, top: TopTask, original_payload=None) -> Dict[str, Any]:
        """顶级任务到达后自动让工作台新建一轮演示。"""
        if not self.workbench_url:
            return {"started": False, "reason": "未配置 --workbench-url"}
        payload: Dict[str, Any] = {"task": top.to_dict()}
        if self.formation is not None:
            payload["formation"] = self.formation
        from .console_api import top_task_object
        original = top_task_object(original_payload) if original_payload is not None else {}
        if 'demo_options' in original:
            payload['demo_options'] = original['demo_options']
        request = Request(
            self.workbench_url + "/api/zkk/task",
            data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST")
        try:
            with urlopen(request, timeout=60) as response:
                body = json.loads(response.read().decode("utf-8"))
            return {"started": True, "workbench": self.workbench_url,
                    "run": body.get("run"), "top_task": body.get("top_task"),
                    "message": body.get("message"), "adaptation": body.get("adaptation"), "formation": body.get("formation"),
                    "viewer_url": body.get("viewer_url")}
        except Exception as exc:  # 任务已接收；工作台不可用不能吞掉任务
            return {"started": False, "workbench": self.workbench_url,
                    "error": str(exc)}

    def handle_zkk_command(self, payload: Any) -> Dict[str, Any]:
        normalization = None
        try:
            command = parse_manual_command(payload, self.link.config)
        except WireError:
            # 11_safe 图 2 的 comandType / index/type 写反样例：按命令名回退，
            # 与工作台 /api/zkk/command 使用同一套显式修复。
            from .zkk_command_edit import parse_command
            command, normalization = parse_command(payload, self.link.config)
        if self.link.battle_id and command.battle_id != self.link.battle_id:
            raise WireError("command.battle_id=%r 与当前对局 %r 不一致"
                            % (command.battle_id, self.link.battle_id))
        if command.team_id != self.link.team_id:
            raise WireError("人工命令只能下发己方（当前 %d，收到 %d）"
                            % (self.link.team_id, command.team_id))
        from .workbench_defaults import load_defaults
        from .urban_maps import _map_items
        from map_coordinates import check_point
        bounds=_map_items(load_defaults()['default_map'])['bounds']
        if self.workbench_url:
            with urlopen(self.workbench_url+'/api/interfaces/status',timeout=10) as response:
                state=json.loads(response.read().decode('utf-8'))
            bounds=state['coordinate_system']['bounds']
            for value in state['feedback']['platforms'].values():
                record=self.link.record_for_car_id(value['car_id'])
                if record is not None and value.get('position'):
                    record.position=[value['position']['x'],value['position']['y'],value['altitude_m']]
                    record.yaw_rad=value.get('heading_rad',record.yaw_rad)
        for value in ([command.params['point']] if 'point' in command.params else command.params.get('region',[])):
            check_point(value,bounds,'params')
        frames = command.to_frames(self.link, now=self.link.sim_s)
        data: Dict[str, Any] = {
            "battle_id": command.battle_id,
            "team_id": command.team_id,
            "commandType": command.to_dict()["commandType"],
            "commandIds": list(command.command_ids),
            "frames": frames,
            "next_seq": self.link.seq,
        }
        auto_run = self._replan_workbench(command, payload)
        if auto_run is not None:
            data["auto_run"] = auto_run
        if normalization:
            data["normalization"] = normalization
        return success_payload(data=data)

    def red_target_of(self, command) -> Optional[Dict[str, Any]]:
        """把 params.targetId 对到平台侧登记的目标位姿（对上才给坐标）。"""
        target_id = command.target_id()
        if not target_id:
            return None
        record = self.link.records.get(int(target_id))
        if record is None:
            return None
        return {"target_id": str(target_id),
                "position": dict(zip(('x','y','z'),record.position)),
                "name": record.name or str(target_id),
                "platform_class": record.platform_class or ""}

    def _replan_workbench(self, command, original_payload=None):
        """人工命令到达后让工作台按“编辑配置”同一路径重规划。"""
        if not self.workbench_url:
            return None
        payload: Dict[str, Any] = command.to_dict()
        payload.pop("type_label", None)
        if isinstance(original_payload, dict) and "red_target" in original_payload:
            payload["red_target"] = original_payload["red_target"]
        elif "red_target" not in payload:
            red = self.red_target_of(command)
            if red is not None:
                payload["red_target"] = red
        if isinstance(original_payload, dict) and "base_run" in original_payload:
            payload["base_run"] = original_payload["base_run"]
        request = Request(
            self.workbench_url + "/api/zkk/command",
            data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST")
        try:
            with urlopen(request, timeout=60) as response:
                body = json.loads(response.read().decode("utf-8"))
        except HTTPError as exc:
            try:
                detail = exc.read().decode("utf-8")
            except Exception:
                detail = ""
            return {"started": False, "workbench": self.workbench_url,
                    "error": detail or str(exc)}
        except Exception as exc:  # 命令已翻译成帧；工作台不可用不能吞掉命令
            return {"started": False, "workbench": self.workbench_url,
                    "error": str(exc)}
        return {"started": True, "workbench": self.workbench_url,
                "run": body.get("run"), "edit_config": body.get("edit_config"),
                "adaptation": body.get("adaptation"),
                "live": body.get("live"), "resumed": body.get("resumed"),
                "base_sim_s": body.get("base_sim_s"),
                "note": body.get("note"),
                "viewer_url": body.get("viewer_url")}

    def handle_summary(self, query: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        query = query or {}
        return build_summary(
            self.link, self.top_task,
            current_time=query.get("current_time"),
            control_mode=query.get("control_mode"),
            command_png=query.get("command_png"))

    def handle_detail(self, query: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        query = query or {}
        try:
            since = int(query.get("since_seq") or query.get("seq_no") or 0)
        except (TypeError, ValueError):
            raise WireError("since_seq 必须是非负整数")
        if since < 0:
            raise WireError("since_seq 必须是非负整数")
        return build_detail(self.link, self.top_task, since_seq=since)

    # ---------------- 22_need ----------------
    def handle_message(self, payload: Any) -> Dict[str, Any]:
        result = self.link.ingest(payload)
        return success_payload(data=result, next_seq=self.link.seq)

    def handle_outbox(self, query: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        query = query or {}
        try:
            since = int(query.get("since_seq") or 0)
        except (TypeError, ValueError):
            raise WireError("since_seq 必须是非负整数")
        frames = self.link.outbox_since(since)
        return success_payload(data={
            "frames": frames,
            "next_seq": self.link.seq,
        })

    def handle_state(self) -> Dict[str, Any]:
        return success_payload(data={
            "battle_id": self.link.battle_id,
            "team_id": self.link.team_id,
            "match": dict(self.link.match),
            "top_task": self.top_task.to_dict() if self.top_task else None,
            "platforms": self.link.state_snapshot(),
            "events": len(self.link.events),
            "hits": len(self.link.hits),
            "outbox": self.link.seq,
        })


# ---------------------------------------------------------------------------
# HTTP 层
# ---------------------------------------------------------------------------
def _json_bytes(value: Any) -> bytes:
    return json.dumps(value, ensure_ascii=False).encode("utf-8")


def make_handler(gateway: Gateway):
    class Handler(BaseHTTPRequestHandler):
        server_version = "MARLPlatformGateway/1.0"

        def log_message(self, fmt, *args):
            pass

        def _send(self, status: int, body: Any):
            data = _json_bytes(body)
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(data)

        def _query(self) -> Dict[str, Any]:
            parsed = parse_qs(urlparse(self.path).query)
            return {key: values[-1] for key, values in parsed.items()}

        def _read_json(self) -> Any:
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                raise WireError("Content-Length 必须是整数")
            if length <= 0:
                raise WireError("请求体不能为空")
            if length > MAX_BODY:
                raise WireError("请求体超过 %d 字节上限" % MAX_BODY)
            raw = self.rfile.read(length)
            try:
                return json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, ValueError) as exc:
                raise WireError("请求体不是合法 JSON: %s" % exc)

        def do_GET(self):
            path = urlparse(self.path).path.rstrip("/") or "/"
            try:
                if path == "/health":
                    return self._send(200, success_payload(
                        service="marl-platform-gateway"))
                if path in ("/api/zkk/command", "/api/zkk/summary"):
                    return self._send(200, gateway.handle_summary(self._query()))
                if path == "/api/zkk/normal":
                    return self._send(200, gateway.handle_detail(self._query()))
                if path == "/api/link/outbox":
                    return self._send(200, gateway.handle_outbox(self._query()))
                if path == "/api/link/state":
                    return self._send(200, gateway.handle_state())
                return self._send(404, error_payload("接口不存在: %s" % path))
            except (WireError, ValueError) as exc:
                return self._send(400, error_payload(str(exc)))

        def do_POST(self):
            path = urlparse(self.path).path.rstrip("/") or "/"
            try:
                payload = self._read_json()
                if path in TOP_GOAL_PATHS:
                    return self._send(200, gateway.handle_zkk_task(payload))
                if path in COMMAND_PATHS:
                    return self._send(200, gateway.handle_zkk_command(payload))
                if path == "/api/link/message":
                    return self._send(200, gateway.handle_message(payload))
                return self._send(404, error_payload("接口不存在: %s" % path))
            except (WireError, ValueError) as exc:
                return self._send(400, error_payload(str(exc)))
            except Exception as exc:  # pragma: no cover - 兜底，避免服务退出
                return self._send(500, error_payload("内部错误: %s" % exc))

    return Handler


class GatewayServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address: Tuple[str, int], gateway: Gateway):
        super().__init__(address, make_handler(gateway))
        self.gateway = gateway


def serve_ports(gateway: Gateway, host: str = "127.0.0.1",
                ports: Tuple[int, ...] = (DEFAULT_TOP_PORT,
                                          DEFAULT_COMMAND_PORT)) -> None:
    """同时监听多个端口，共用同一个 Gateway 实例。

    默认 8075（顶级任务 `/api/sendTopGoal`）和 50000（人工命令
    `/api/sendCommand`）；两个端口都保留旧路径别名，状态互通。
    """
    unique = []
    for port in ports:
        if port not in unique:
            unique.append(port)
    servers = []
    try:
        for port in unique:
            servers.append(GatewayServer((host, port), gateway))
    except OSError:
        for server in servers:
            server.server_close()
        raise
    print("MARL platform gateway (11_safe):", flush=True)
    for server in servers:
        address, actual_port = server.server_address[:2]
        print("  http://%s:%d  POST /api/sendTopGoal, POST /api/sendCommand"
              % (address, actual_port), flush=True)
    print("  兼容旧路径: /api/zkk/task, /api/zkk/command", flush=True)
    print("  22_need: POST /api/link/message, GET /api/link/outbox, "
          "GET /api/link/state", flush=True)
    if gateway.workbench_url:
        print("  顶级任务自动新建工作台运行: %s/api/zkk/task"
              % gateway.workbench_url, flush=True)
    threads = [threading.Thread(target=server.serve_forever, daemon=True)
               for server in servers]
    for thread in threads:
        thread.start()
    try:
        while any(thread.is_alive() for thread in threads):
            for thread in threads:
                thread.join(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        for server in servers:
            try:
                server.shutdown()
            except Exception:
                pass
        for server in servers:
            server.server_close()


def serve(gateway: Gateway, host: str = "127.0.0.1", port: int = 8770) -> None:
    """单端口兼容入口：该端口同时提供新、旧路径。"""
    serve_ports(gateway, host=host, ports=(port,))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m interop.gateway",
        description="11_safe 与 22_need 本地接口网关")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=None,
                        help="单端口兼容模式；给出时只监听该端口")
    parser.add_argument("--top-port", type=int, default=DEFAULT_TOP_PORT,
                        help="顶级任务端口，默认 8075")
    parser.add_argument("--command-port", type=int, default=DEFAULT_COMMAND_PORT,
                        help="人工命令端口，默认 50000")
    parser.add_argument("--formation", default="",
                        help="编成表 JSON；用于登记 CarID 与平台类型")
    parser.add_argument("--config", default="",
                        help="平台接口配置；缺省 config/platform_link.json")
    parser.add_argument("--battle-id", default="")
    parser.add_argument("--team-id", type=int, choices=(1, 2), default=1)
    parser.add_argument("--workbench-url", default="http://127.0.0.1:8766",
                        help="收到顶级任务后自动新建演示的工作台地址；空字符串关闭")
    return parser


def main(argv: Optional[list] = None) -> int:
    args = build_parser().parse_args(argv)
    from .message import load_json
    formation = load_json(args.formation) if args.formation else None
    config = PlatformLinkConfig.load(args.config or None)
    gateway = Gateway(formation=formation, config=config,
                      battle_id=args.battle_id or None, team_id=args.team_id,
                      workbench_url=args.workbench_url or None)
    ports = ((args.port,) if args.port is not None
             else (args.top_port, args.command_port))
    serve_ports(gateway, host=args.host, ports=ports)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
