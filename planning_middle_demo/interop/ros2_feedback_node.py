# -*- coding: utf-8 -*-
"""ROS 2 反馈订阅节点：下级平台 JSON → 工作台 /api/platform/feedback。

下级平台按 ``docs/下级平台反馈接口_ROS2话题与JSON格式.md`` 发布
``std_msgs/msg/String``；本节点只做转发，不依赖工作台内部对象。

运行（在已加载 ROS 2 环境的终端）：

    python3 interop/ros2_feedback_node.py \
        --topic /marl/feedback/state \
        --workbench-url http://127.0.0.1:8766

没有 ROS 2 时可用 ``--replay messages.jsonl`` 做本地回放验证。
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time
from typing import Any, Dict, Iterable, List
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

DEFAULT_TOPIC = "/marl/feedback/state"


def post(workbench_url: str, payload: Any, timeout: float = 5.0) -> Dict[str, Any]:
    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    request = Request(workbench_url.rstrip("/") + "/api/platform/feedback",
                      data=data, headers={"Content-Type": "application/json"},
                      method="POST")
    with urlopen(request, timeout=timeout) as response:
        return json.loads(response.read().decode("utf-8"))


def parse_message(text: str) -> Any:
    try:
        payload = json.loads(text)
    except ValueError as exc:
        raise ValueError("反馈不是合法 JSON: %s" % exc)
    if isinstance(payload, dict) and isinstance(payload.get("data"), str):
        return parse_message(payload["data"])
    return payload


def forward(args, payload: Any) -> None:
    if args.dry_run:
        print("DRY", json.dumps(payload, ensure_ascii=False)[:500], flush=True)
        return
    try:
        result = post(args.workbench_url, payload)
        print("OK", result.get("accepted", 0), "/", result.get("received", 0),
              flush=True)
    except (HTTPError, URLError, ValueError, OSError) as exc:
        print("ERR", exc, flush=True)


def replay(args) -> int:
    path = Path(args.replay)
    if not path.is_file():
        print("找不到回放文件: %s" % path, file=sys.stderr)
        return 2
    delay = 1.0 / max(0.1, float(args.rate or 2.0))
    count = 0
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        forward(args, parse_message(line))
        count += 1
        if args.replay_delay:
            time.sleep(delay)
    print("回放完成：%d 条 → %s" % (count, args.workbench_url), flush=True)
    return 0


def run_ros(args) -> int:
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from std_msgs.msg import String
    except ImportError as exc:
        print("未找到 ROS 2 Python 环境（rclpy/std_msgs）：%s" % exc,
              file=sys.stderr)
        print("请先 source /opt/ros/<distro>/setup.bash，或使用 --replay 本地验证。",
              file=sys.stderr)
        return 2

    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(args.qos_depth)),
    )

    class FeedbackBridge(Node):
        def __init__(self):
            super().__init__("marl_feedback_bridge")
            self.create_subscription(String, args.topic, self.callback, qos)
            self.get_logger().info(
                "feedback bridge → %s；订阅 %s"
                % (args.workbench_url, args.topic))

        def callback(self, msg):
            try:
                payload = parse_message(msg.data)
            except ValueError as exc:
                self.get_logger().warning(str(exc))
                return
            forward(args, payload)

    rclpy.init(args=None)
    node = FeedbackBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="ROS 2 下级平台反馈 → 工作台")
    parser.add_argument("--topic", default=DEFAULT_TOPIC,
                        help="状态话题，只订阅这一个；默认 %s" % DEFAULT_TOPIC)
    parser.add_argument("--workbench-url", default="http://127.0.0.1:8766",
                        help="工作台 HTTP 地址")
    parser.add_argument("--qos-depth", type=int, default=50)
    parser.add_argument("--dry-run", action="store_true", help="只打印不转发")
    parser.add_argument("--replay", default="",
                        help="本地 JSONL 回放（不启动 ROS 2），每行一条反馈")
    parser.add_argument("--rate", type=float, default=2.0,
                        help="回放速率（条/秒）")
    parser.add_argument("--replay-delay", action="store_true",
                        help="回放时按 --rate 间隔发送")
    return parser


def main(argv: List[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.replay:
        return replay(args)
    return run_ros(args)


if __name__ == "__main__":
    raise SystemExit(main())
