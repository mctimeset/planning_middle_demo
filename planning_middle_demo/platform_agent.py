"""单平台智能体接收端：收到任务指令后回传“收到”。"""

import argparse
import json
import sys

from platform_receipts import PlatformAgent, TcpPlatformServer


def main(argv=None):
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-no', type=int, required=True)
    parser.add_argument('--transport', choices=('tcp', 'ros2'), default='tcp')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=0, help='TCP 监听端口；0 为自动分配')
    parser.add_argument('--namespace', default=None, help='ROS 2 命名空间；默认沿用 FLEET_CONTAINER_NAME')
    args = parser.parse_args(argv)
    try:
        agent = PlatformAgent(args.robot_no)
        if args.transport == 'ros2':
            from interop.platform_receipts_ros2 import run_ros_agent
            run_ros_agent(agent, args.robot_no, args.namespace)
        else:
            if not 0 <= args.port <= 65535:
                raise ValueError('port 必须在 0 到 65535 之间')
            with TcpPlatformServer((args.host, args.port), agent) as server:
                host, port = server.server_address
                print(json.dumps(dict(worker_id=agent.worker_id, host=host, port=port,
                                      status='listening', receipt='收到'), ensure_ascii=False), flush=True)
                try:
                    server.serve_forever(poll_interval=0.1)
                except KeyboardInterrupt:
                    pass
    except (ValueError, OSError) as exc:
        parser.exit(2, '单平台通信启动失败：%s\n' % exc)
    return 0


if __name__ == '__main__':
    sys.exit(main())
