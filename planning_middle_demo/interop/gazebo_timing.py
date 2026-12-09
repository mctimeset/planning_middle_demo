"""Two optional latency records, stored alongside the existing run artifacts."""
import argparse
import json
import logging
import math
import os
from pathlib import Path
import statistics

PREFIX = '@@GAZEBO_TIMING@@'
COMMAND_FILE = 'gazebo_command_timing.jsonl'
POSE_FILE = 'gazebo_pose_timing.jsonl'
SUMMARY_FILE = 'gazebo_timing_summary.json'


def enabled():
    return os.environ.get('GAZEBO_LATENCY_TIMING', '1').lower() not in ('0', 'false', 'no')


def command_record(directory, line, publish_id):
    if not line.startswith(PREFIX):
        return None
    try:
        incoming = json.loads(line[len(PREFIX):])
        if incoming['run_id'] != directory.name or incoming['publish_id'] != publish_id:
            raise ValueError('计时关联编号不匹配')
        start, end = incoming['t_publish_ns'], incoming['t_receive_ns']
        if type(start) is not int or type(end) is not int or start < 0 or end < start:
            raise ValueError('命令计时时间戳无效')
        row = {key: incoming[key] for key in ('run_id', 'publish_id', 'instance', 'robot_name', 'topic')}
        row.update(t_publish_ns=start, t_receive_ns=end, transport_ms=(end-start)/1e6,
                   clock='monotonic_ns')
        with (directory / COMMAND_FILE).open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
        return row
    except (OSError, ValueError, KeyError, TypeError):
        logging.getLogger(__name__).exception('命令计时记录未保存，运动发布继续')
        return None


def _source_time(pose, key):
    exact = pose.get(key + '_ns')
    if type(exact) is int and exact > 0:
        return exact, 'unix_ns'
    value = pose.get(key)
    try:
        if type(value) in (int, float) and math.isfinite(value) and value > 0:
            return round(value * 1e9), 'unix_seconds'
    except (OverflowError, ValueError):
        pass
    return None, 'missing'


def pose_record(record):
    pose = record['pose']
    source, source_kind = _source_time(pose, 'source_unix')
    bridge, bridge_kind = _source_time(pose, 'bridge_unix')
    value = None if source is None or bridge is None else (bridge-source)/1e6
    return dict(run_id=record['run_id'], capture_id=record['capture_id'],
        robot_name=pose['robot_name'], instance_id=pose.get('instance_id'),
        source_session=pose.get('session'), source_epoch=pose.get('epoch'), seq=pose.get('seq'),
        source_unix_ns=source, bridge_unix_ns=bridge, upstream_ms=value,
        source_timestamp_kind=source_kind, bridge_timestamp_kind=bridge_kind,
        status='missing_timestamp' if value is None else 'invalid_timestamp' if value < 0 else 'ok')


def summarize(directory):
    directory = Path(directory).resolve()
    if not directory.is_dir():
        raise ValueError('运行结果目录不存在')
    def metric(filename, key):
        values = []
        missing = negative = malformed = 0
        path = directory / filename
        if path.exists():
            with path.open(encoding='utf-8') as stream:
                for line in stream:
                    if not line.strip():
                        continue
                    try:
                        item = json.loads(line)
                        value = item.get(key)
                        if type(value) not in (int, float) or not math.isfinite(value):
                            missing += 1
                        elif value < 0:
                            negative += 1
                        else:
                            values.append(value)
                    except (ValueError, AttributeError):
                        malformed += 1
        values.sort()
        result = dict(count=len(values), missing_timestamp=missing, negative_timestamp=negative,
                      malformed=malformed)
        if values:
            result.update(mean_ms=round(statistics.mean(values), 2),
                p50_ms=round(statistics.median(values), 2),
                p95_ms=round(values[max(0, math.ceil(.95*len(values))-1)], 2),
                max_ms=round(values[-1], 2))
        return result
    result = dict(run_id=directory.name,
        transport_ms=metric(COMMAND_FILE, 'transport_ms'),
        upstream_ms=metric(POSE_FILE, 'upstream_ms'))
    (directory / SUMMARY_FILE).write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    return result


def main():
    parser = argparse.ArgumentParser(description='汇总Gazebo命令下达所需时间和位姿获取时延')
    parser.add_argument('run_directory', type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(args.run_directory), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
