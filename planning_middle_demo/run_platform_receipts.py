"""规划并下发首批单平台指令，收集“收到”回执；不模拟任务执行。"""

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import uuid

from contracts_v2 import check_scenario_v2
from coordinator_v2 import CoordinatorV2
from platform_receipts import ReceiptBridge, TcpReceiptTransport

ROOT = Path(__file__).resolve().parent


def collect_receipts(scenario, transport, run_id=None, planner=None):
    check_scenario_v2(scenario)
    core = CoordinatorV2(scenario, run_id=run_id or 'receipts-' + uuid.uuid4().hex,
                         motion='real', H=scenario.get('H', 20),
                         K=scenario.get('K', 5), planner=planner)
    # This entry point checks the first dispatch batch, without a simulation loop.
    commands = core.step(0)
    results = ReceiptBridge(transport).dispatch(core, commands, 0)
    report = core.report()
    confirmed = sum(result['received'] and not result['error'] for result in results)
    report.update(
        communication=dict(transport=type(transport).__name__, scope='first_dispatch_batch',
                           sent=len(commands), received=confirmed,
                           all_received=bool(commands) and confirmed == len(commands),
                           results=results),
        execution_verified=False,
        limitation='本轮仅验证首批任务指令与“收到”回执；不执行任务，不证明移动、停止或任务完成。',
    )
    return report, core.audit, commands


def main(argv=None):
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', type=Path, default=ROOT / 'config/platform_receipt_demo.json')
    parser.add_argument('--transport', choices=('tcp', 'ros2'), default='tcp')
    parser.add_argument('--endpoints', type=Path, help='TCP 平台地址表，键为 rover_XX')
    parser.add_argument('--namespace', default=None)
    parser.add_argument('--timeout', type=float, default=3.0, help='每次请求超时秒数')
    parser.add_argument('--retries', type=int, default=1, help='超时或连接失败后的重试次数')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args(argv)
    transport = None
    try:
        scenario = json.loads(args.scenario.read_text(encoding='utf-8-sig'))
        check_scenario_v2(scenario)
        if args.transport == 'tcp':
            if args.endpoints is None:
                raise ValueError('TCP 通信需要 --endpoints 平台地址表')
            endpoints = json.loads(args.endpoints.read_text(encoding='utf-8-sig'))
            transport = TcpReceiptTransport(endpoints, args.timeout, args.retries)
        else:
            from interop.platform_receipts_ros2 import RosReceiptTransport
            transport = RosReceiptTransport([p['robot_no'] for p in scenario['platforms']],
                                            args.timeout, args.retries, args.namespace)
        out = args.out or ROOT / 'outputs' / datetime.now().strftime('platform_receipts_%Y%m%d_%H%M%S_%f')
        # Reserve an independent directory before sending, so evidence is not overwritten.
        out.mkdir(parents=True, exist_ok=False)
        report, audit, commands = collect_receipts(scenario, transport, run_id=out.name)
        for name, value in (('report.json', report), ('commands.json', commands), ('scenario.json', scenario)):
            (out / name).write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
        with (out / 'trace.jsonl').open('w', encoding='utf-8') as handle:
            for row in audit:
                handle.write(json.dumps(row, ensure_ascii=False) + '\n')
        for result in report['communication']['results']:
            print('%s | %s | %s%s' % (result['worker_id'], result['command_id'], result['message'],
                                       '：' + result['error'] if result['error'] else ''))
        if not commands:
            print('首批没有可下发指令；未完成通信验证。')
        print('收到 %d/%d；仅确认接收。记录：%s' % (
            report['communication']['received'], len(commands), out.resolve()))
        return 0 if report['communication']['all_received'] else 2
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.exit(2, '单平台通信失败：%s\n' % exc)
    finally:
        if transport is not None:
            transport.close()


if __name__ == '__main__':
    sys.exit(main())
