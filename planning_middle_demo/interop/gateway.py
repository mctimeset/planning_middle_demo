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

网关默认监听 0.0.0.0，向局域网提供原有 HTTP JSON 接口。
工作台转发仍使用接收端本机地址，两个端口共享同一业务状态。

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
import logging
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, Optional, Tuple
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, urlparse
from urllib.request import Request, urlopen

from .console_api import (TopTask, build_detail, build_summary,
                          error_payload, parse_manual_command,
                          parse_top_task, success_payload)
from .errors import WireError
from .gateway_timing import ValidationTiming
from .platform_protocol import PlatformLink, PlatformLinkConfig

MAX_BODY = 1 << 20
DEFAULT_TOP_PORT = 8075
DEFAULT_COMMAND_PORT = 50000
REQUEST_TIMEOUT_S = 10.0
LOG = logging.getLogger(__name__)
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
        self.request_lock = threading.Lock()
        self.listeners = []

    # ---------------- 11_safe ----------------
    def handle_zkk_task(self, payload: Any, *, timing=None) -> Dict[str, Any]:
        top = parse_top_task(payload, self.link.config)
        from .workbench_defaults import load_defaults
        from .urban_maps import load_map, MAP_IDS
        from map_coordinates import validate_message
        defaults=load_defaults()
        options=payload.get("demo_options",{}) if isinstance(payload,dict) else {}
        if not isinstance(options,dict) or options.get('map_id',defaults['default_map']) not in MAP_IDS:
            raise WireError('demo_options.map_id 必须选择已登记的米制地图')
        validate_message(top.to_message(self.link.config),load_map(options.get("map_id",defaults["default_map"]))["bounds"])
        message = top.to_message(self.link.config)
        if self.formation is not None:
            # 只做 4.1 契约校验；校验失败不写状态，避免坏任务覆盖当前对局。
            from .message import parse_message
            parse_message(message, self.formation)
        task = message["tasks"][0]
        if timing is not None:
            timing.finish()
        auto_run = self._start_workbench(top, payload)
        # 工作台明确拒绝新运行时，保留当前已登记的任务和平台上下文。
        if auto_run.get('workbench_status') != 409:
            self.top_task = top
            self.message = message
            self.link.set_top_task(top)
        if auto_run.get('started') and isinstance(auto_run.get('formation'),dict):
            self.formation=auto_run['formation']
            self.link=PlatformLink.from_formation(self.formation,config=self.link.config,battle_id=top.battle_id,team_id=top.team_id)
            self.link.set_top_task(top)
        if auto_run.get('started') and isinstance(auto_run.get('message'), dict):
            message = self.message = auto_run['message']
            task = message['tasks'][0]
        LOG.info("顶级任务 goal_id=%s started=%s run=%s", top.goal_id,
                 auto_run.get('started'), (auto_run.get('run') or {}).get('id'))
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
        except HTTPError as exc:
            return self._workbench_http_error(exc)
        except Exception as exc:  # 任务已接收；工作台不可用不能吞掉任务
            LOG.error("顶级任务工作台启动失败: %s", exc)
            return {"started": False, "workbench": self.workbench_url,
                    "error": str(exc)}

    def _workbench_http_error(self, error):
        """向发送端保留工作台的具体错误和 HTTP 状态。"""
        detail = error.read().decode('utf-8', errors='replace')
        try:
            response = json.loads(detail)
            if isinstance(response, dict):
                detail = response.get('error') or detail
        except ValueError:
            pass
        detail = detail or str(error)
        LOG.error("工作台拒绝请求 status=%s: %s", error.code, detail)
        return dict(started=False, workbench=self.workbench_url,
                    workbench_status=error.code, error=detail)

    def handle_zkk_command(self, payload: Any, *, timing=None) -> Dict[str, Any]:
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
        from .urban_maps import load_map
        from map_coordinates import check_point
        bounds=load_map(load_defaults()['default_map'])['bounds']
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
        for car_id in command.command_ids:
            if self.link.record_for_car_id(car_id) is None:
                raise WireError("commandIds 中的 CarID %d 未在编成/平台状态中登记" % car_id)
        if timing is not None:
            timing.finish()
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
            return self._workbench_http_error(exc)
        except Exception as exc:  # 命令已翻译成帧；工作台不可用不能吞掉命令
            LOG.error("人工命令工作台连接失败: %s", exc)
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

        def setup(self):
            self.request.settimeout(REQUEST_TIMEOUT_S)
            super().setup()

        def log_message(self, fmt, *args):
            LOG.info("client=%s port=%s %s", self.client_address[0],
                     self.server.server_port, fmt % args)

        def _send(self, status: int, body: Any):
            timing = getattr(self, 'validation_timing', None)
            if timing is not None and isinstance(body, dict):
                body = dict(body, timing=timing.finish('invalid' if status == 400 else 'not_validated'))
            data = _json_bytes(body)
            try:
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.wfile.write(data)
            except (ConnectionError, TimeoutError):
                LOG.warning("响应连接已断开 client=%s path=%s",
                            self.client_address[0], self.path)

        def _query(self) -> Dict[str, Any]:
            parsed = parse_qs(urlparse(self.path).query)
            return {key: values[-1] for key, values in parsed.items()}

        def _read_json(self) -> Any:
            if self.headers.get('Transfer-Encoding'):
                raise WireError("请使用 Content-Length 发送完整 JSON 请求体")
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                raise WireError("Content-Length 必须是整数")
            if length <= 0:
                raise WireError("请求体不能为空")
            if length > MAX_BODY:
                raise WireError("请求体超过 %d 字节上限" % MAX_BODY)
            raw = self.rfile.read(length)
            if len(raw) != length:
                raise WireError("请求体不完整：声明 %d 字节，收到 %d 字节" % (length, len(raw)))
            timing = getattr(self, 'validation_timing', None)
            if timing is not None:
                timing.body_received()
            try:
                return json.loads(raw.decode("utf-8-sig"))
            except (UnicodeDecodeError, ValueError) as exc:
                raise WireError("请求体不是合法 JSON: %s" % exc)

        def do_GET(self):
            path = urlparse(self.path).path.rstrip("/") or "/"
            try:
                if path == "/health":
                    return self._send(200, success_payload(
                        service="marl-platform-gateway", listeners=gateway.listeners,
                        workbench=gateway.workbench_url,
                        busy=gateway.request_lock.locked()))
                if not gateway.request_lock.acquire(blocking=False):
                    return self._send(409, error_payload("接口正在处理指令，请等待当前响应后再发送"))
                try:
                    return self._get(path)
                finally:
                    gateway.request_lock.release()
            except (WireError, ValueError) as exc:
                return self._send(400, error_payload(str(exc)))

        def _get(self, path):
            if path in ("/api/zkk/command", "/api/zkk/summary"):
                return self._send(200, gateway.handle_summary(self._query()))
            if path == "/api/zkk/normal":
                return self._send(200, gateway.handle_detail(self._query()))
            if path == "/api/link/outbox":
                return self._send(200, gateway.handle_outbox(self._query()))
            if path == "/api/link/state":
                return self._send(200, gateway.handle_state())
            return self._send(404, error_payload("接口不存在: %s" % path))

        def do_POST(self):
            path = urlparse(self.path).path.rstrip("/") or "/"
            self.validation_timing = (ValidationTiming(path, self.client_address[0])
                if path in TOP_GOAL_PATHS + COMMAND_PATHS else None)
            try:
                payload = self._read_json()
                if not gateway.request_lock.acquire(blocking=False):
                    return self._send(409, error_payload("接口正在处理指令，请等待当前响应后再发送"))
                try:
                    if path in TOP_GOAL_PATHS:
                        return self._send(200, gateway.handle_zkk_task(payload, timing=self.validation_timing))
                    if path in COMMAND_PATHS:
                        return self._send(200, gateway.handle_zkk_command(payload, timing=self.validation_timing))
                    if path == "/api/link/message":
                        return self._send(200, gateway.handle_message(payload))
                    return self._send(404, error_payload("接口不存在: %s" % path))
                finally:
                    gateway.request_lock.release()
            except TimeoutError:
                return self._send(408, error_payload("读取请求超时，请发送完整 JSON"))
            except ConnectionError:
                LOG.warning("请求连接已中断 client=%s path=%s", self.client_address[0], path)
            except (WireError, ValueError) as exc:
                return self._send(400, error_payload(str(exc)))
            except URLError as exc:
                LOG.error("工作台连接失败: %s", exc)
                return self._send(502, error_payload("工作台连接失败: %s" % exc))
            except Exception as exc:  # pragma: no cover - 兜底，避免服务退出
                LOG.exception("接口处理失败 path=%s", path)
                return self._send(500, error_payload("内部错误: %s" % exc))

    return Handler


class GatewayServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address: Tuple[str, int], gateway: Gateway):
        super().__init__(address, make_handler(gateway))
        self.gateway = gateway


class GatewayService:
    """双端口接收资源；全部绑定成功后启动，停止时回收监听线程。"""

    def __init__(self, gateway, host="0.0.0.0",
                 ports=(DEFAULT_TOP_PORT, DEFAULT_COMMAND_PORT)):
        self.gateway, self.host, self.ports = gateway, host, ports
        self.servers, self.threads = [], []

    def start(self):
        if self.servers:
            raise RuntimeError("接收服务已启动")
        if not self.ports or any(type(p) is not int or not 0 <= p <= 65535 for p in self.ports):
            raise ValueError("接收端口必须在 0~65535 范围；0 用于自动分配测试端口")
        logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
        unique = []
        for port in self.ports:
            if port == 0 or port not in unique:
                unique.append(port)
        try:
            for port in unique:
                self.servers.append(GatewayServer((self.host, port), self.gateway))
        except OSError:
            for server in self.servers:
                server.server_close()
            self.servers.clear()
            raise
        self.gateway.listeners = [dict(host=s.server_address[0], port=s.server_port)
                                  for s in self.servers]
        for server in self.servers:
            thread = threading.Thread(target=server.serve_forever,
                kwargs=dict(poll_interval=.1), daemon=True,
                name='interface-%d' % server.server_port)
            thread.start()
            self.threads.append(thread)
            LOG.info("接收端已监听 http://%s:%d，健康检查 /health",
                     server.server_address[0], server.server_port)
        LOG.info("顶级任务 POST /api/sendTopGoal；人工命令 POST /api/sendCommand；转发工作台 %s",
                 self.gateway.workbench_url or '未配置')
        return self

    def stop(self):
        for server in self.servers:
            server.shutdown()
            server.server_close()
        for thread in self.threads:
            thread.join(timeout=2)
        self.servers.clear()
        self.threads.clear()
        self.gateway.listeners = []

    def wait(self):
        while any(thread.is_alive() for thread in self.threads):
            for thread in self.threads:
                thread.join(.2)


def serve_ports(gateway: Gateway, host: str = "0.0.0.0",
                ports: Tuple[int, ...] = (DEFAULT_TOP_PORT,
                                          DEFAULT_COMMAND_PORT)) -> None:
    """同时监听多个端口，共用同一个 Gateway 实例。

    默认 8075（顶级任务 `/api/sendTopGoal`）和 50000（人工命令
    `/api/sendCommand`）；两个端口都保留旧路径别名，状态互通。
    """
    service = GatewayService(gateway, host, ports).start()
    try:
        service.wait()
    except KeyboardInterrupt:
        pass
    finally:
        service.stop()


def serve(gateway: Gateway, host: str = "127.0.0.1", port: int = 8770) -> None:
    """单端口兼容入口：该端口同时提供新、旧路径。"""
    serve_ports(gateway, host=host, ports=(port,))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m interop.gateway",
        description="11_safe 与 22_need 局域网接口网关")
    parser.add_argument("--host", default="0.0.0.0", help="监听地址，默认所有 IPv4 网络接口")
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
    try:
        serve_ports(gateway, host=args.host, ports=ports)
    except (OSError, ValueError) as error:
        parser = build_parser()
        parser.exit(2, '接口启动失败：%s\n' % error)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
