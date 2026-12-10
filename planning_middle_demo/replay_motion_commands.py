#!/usr/bin/env python3
"""Check or replay a Workbench motion export inside the R2 Gazebo container."""

import argparse
from collections import defaultdict
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import time
import threading


INSTANCE = "container_00"
ZERO = (0.0,) * 6
PUBLISH_RATE_HZ = 2.0


def sampled_schedule(schedule):
    """Sample the original controls at 2 Hz without rewriting the trajectory."""
    duration=schedule[-1][0]
    current={robot:ZERO for _,values in schedule for robot in values}
    index=0
    for tick in range(math.ceil(duration*PUBLISH_RATE_HZ)):
        offset=tick/PUBLISH_RATE_HZ
        while index<len(schedule) and schedule[index][0]<=offset:
            current.update(schedule[index][1]);index+=1
        yield offset,dict(current)
    # Wait to the original end; the finally block sends the explicit stop.
    yield duration,{}


def load_motion(path):
    data = json.loads(path.read_bytes())
    if (data["format"], data["velocity_frame"], data["time_units"], data["position_units"]) != (
        "workbench-motion-replay/v1", "body", "s", "m"
    ):
        raise ValueError("Unsupported motion format, velocity frame, or units")
    poses = {}
    topics = {}
    for platform in data["platforms"]:
        topic = platform["topic"]
        match = re.fullmatch(r"(?:/[^/]+)+/(robot_[0-9]{3})/cmd_vel", topic)
        if not match or topic in topics or int(match[1][-3:]) != platform["robot_id"]:
            raise ValueError(f"Unexpected or duplicate platform topic: {topic}")
        robot = topics[topic] = match[1]
        pose = tuple(map(float, platform["initial_pose"]))
        if len(pose) != 4 or not all(map(math.isfinite, pose)):
            raise ValueError(f"Invalid initial pose: {robot}")
        poses[robot] = pose

    traces = defaultdict(list)
    for command in data["commands"]:
        robot = topics[command["topic"]]
        start = float(command["at_s"])
        duration = float(command["duration_s"])
        velocity = tuple(float(command["twist"][kind][axis])
                         for kind in ("linear", "angular") for axis in "xyz")
        if not all(map(math.isfinite, (start, duration, *velocity))) or start < 0 or duration <= 0:
            raise ValueError(f"Invalid timing or Twist: {command['command_id']}")
        if int(robot[-3:]) != command["robot_id"]:
            raise ValueError(f"Command robot and topic differ: {command['command_id']}")
        traces[robot].append((round(start, 9), round(start + duration, 9), velocity))
    if not traces or set(poses) != set(traces):
        raise ValueError("Platform and command lists differ or are empty")

    events = defaultdict(dict)
    for robot, commands in traces.items():
        previous_end = 0.0
        for start, end, velocity in sorted(commands):
            if start < previous_end or end <= start:
                raise ValueError(f"Overlapping commands or zero interval: {robot} at {start}s")
            if previous_end and start > previous_end:
                events[previous_end][robot] = ZERO
            events[start][robot] = velocity
            previous_end = end
        events[previous_end][robot] = ZERO
    schedule = sorted(events.items())
    print(f"{len(data['commands'])} commands, {len(poses)} robots, {schedule[-1][0]:.3f} sim seconds")
    return poses, schedule


def command_topic(template, instance, robot):
    """Render a routing name without changing the saved motion input."""
    import string
    for _, field, spec, conversion in string.Formatter().parse(template):
        if field is not None and (field not in ('instance', 'robot', 'robot_id')
                or conversion or spec not in ('', '03d')
                or spec and field != 'robot_id'):
            raise ValueError('话题模板只支持 {instance}、{robot}、{robot_id:03d}')
    value = template.format(instance=instance, robot=robot, robot_id=int(robot[-3:]))
    if not re.fullmatch(r'/[A-Za-z0-9_/-]+', value) or '//' in value:
        raise ValueError('话题必须是有效的绝对路径')
    return value


class CommandTiming:
    """One matched command sample per robot; all timestamps use one local clock."""
    def __init__(self, Node, Twist, destinations, metadata, instance):
        self.node = Node()
        self.lock = threading.Lock()
        self.destinations = destinations
        self.metadata = metadata
        self.instance = instance
        self.pending = {}
        self.seen = set()
        self.counter = 0
        self.callbacks = []
        self.disabled = False
        for robot, topic in destinations.items():
            def callback(message, robot=robot, topic=topic):
                received = time.perf_counter_ns()
                token = next((row.value[0] for row in message.header.data
                    if row.key == 'project_timing_id' and row.value), None)
                with self.lock:
                    pending = self.pending.get(token)
                    if pending is None or pending[0] != robot or robot in self.seen:
                        return
                    self.seen.add(robot)
                    stamp = pending[1]
                    self.pending = {k:v for k,v in self.pending.items() if v[0] != robot}
                payload = dict(run_id=metadata['run_id'], publish_id=metadata['publish_id'],
                    instance=instance, robot_name=robot, topic=topic,
                    t_publish_ns=stamp, t_receive_ns=received,
                    transport_ms=(received-stamp)/1e6, clock='monotonic_ns')
                print('@@GAZEBO_TIMING@@'+json.dumps(payload), flush=True)
            self.callbacks.append(callback)
            if not self.node.subscribe(Twist, topic, callback):
                self.close()
                raise RuntimeError('计时监听器启动失败：'+topic)

    def mark(self, robot, message):
        if self.disabled:
            return
        try:
            with self.lock:
                if robot in self.seen:
                    return
                self.counter += 1
                token = self.metadata['publish_id'] + ':' + str(self.counter)
                tag = message.header.data.add()
                tag.key = 'project_timing_id'
                tag.value.append(token)
                self.pending[token] = (robot, time.perf_counter_ns())
                old = [key for key,value in self.pending.items() if value[0] == robot]
                for key in old[:-64]:
                    self.pending.pop(key, None)
        except Exception as exc:
            self.disabled = True
            print('命令计时已停用，回放继续：'+str(exc), file=sys.stderr)

    def close(self):
        for topic in self.destinations.values():
            try:
                self.node.unsubscribe(topic)
            except Exception:
                pass
        missing = sorted(set(self.destinations)-self.seen)
        if missing:
            print('命令计时缺少接收样本：'+', '.join(missing), file=sys.stderr)


def gazebo_replay(expected, schedule, send, allow_pose_mismatch, instance=INSTANCE,
                  topic_template='/{robot}/cmd_vel', clock_topic=None, pose_topic=None, timing=None):
    if os.environ.get("GAZEBO_INSTANCE_ID") != instance or not os.environ.get("GZ_PARTITION"):
        raise RuntimeError(f"Run inside the Gazebo container for {instance}; check GAZEBO_INSTANCE_ID and GZ_PARTITION")

    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.transport13 import Node

    clock = None
    observed = {}

    def receive_clock(message):
        nonlocal clock
        clock = message.sim.sec + message.sim.nsec / 1e9

    def receive_poses(message):
        for pose in message.pose:
            if pose.name in expected:
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
                p = pose.position
                observed[pose.name] = (p.x, p.y, p.z, yaw)

    node = Node()
    clock_topic = command_topic(clock_topic or '/world/{instance}/clock', instance, 'robot_001')
    pose_topic = command_topic(pose_topic or '/world/{instance}/pose/info', instance, 'robot_001')
    if not node.subscribe(Clock, clock_topic, receive_clock):
        raise RuntimeError(f"Cannot subscribe to {clock_topic}")
    if not node.subscribe(Pose_V, pose_topic, receive_poses):
        raise RuntimeError(f"Cannot subscribe to {pose_topic}")
    destinations = {robot: command_topic(topic_template, instance, robot) for robot in expected}
    if len(set(destinations.values())) != len(destinations):
        raise ValueError('不同模型的指令话题不能相同，请在模板中保留模型编号')
    for robot, topic in sorted(destinations.items()):
        print(f'{instance}: {robot} -> {topic}', flush=True)
    publishers = {robot: node.advertise(topic, Twist) for robot, topic in destinations.items()}
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        if clock is not None and expected.keys() <= observed.keys() and all(
            publisher.has_connections() for publisher in publishers.values()
        ):
            break
        time.sleep(0.05)
    node.unsubscribe(pose_topic)

    missing = [robot for robot, publisher in publishers.items() if not publisher.has_connections()]
    if missing or clock is None or expected.keys() - observed.keys():
        raise RuntimeError(f"Gazebo preflight failed. Clock: {clock!r}; no subscriber: {missing}; "
                           f"no pose: {sorted(expected.keys() - observed.keys())}. Resume the simulation and check the instance.")

    mismatch = False
    for robot, pose in sorted(expected.items()):
        actual = observed[robot]
        distance = math.dist(actual[:3], pose[:3])
        yaw_error = abs(math.remainder(actual[3] - pose[3], 2 * math.pi))
        mismatch |= distance > 1.0 or yaw_error > 0.15
        fmt = lambda values: ", ".join(f"{value:.2f}" for value in values)
        print(f"{robot}: expected ({fmt(pose)}), actual ({fmt(actual)}), delta {distance:.2f} m / {yaw_error:.2f} rad")
    if not send:
        print("POSE_CHECK=MISMATCH" if mismatch else "POSE_CHECK=MATCH")
        return
    if mismatch and not allow_pose_mismatch:
        raise RuntimeError("Initial poses differ. Load the matching scenario, or use --allow-pose-mismatch to send from the current poses.")

    timing_probe = None
    if timing:
        try:
            timing_probe = CommandTiming(Node, Twist, destinations, timing, instance)
        except Exception as exc:
            print('命令计时未启动，回放继续：'+str(exc), file=sys.stderr)

    def publish(robot, values, measure=True):
        message = Twist()
        message.linear.x, message.linear.y, message.linear.z = values[:3]
        message.angular.x, message.angular.y, message.angular.z = values[3:]
        if timing_probe is not None and measure:
            timing_probe.mark(robot, message)
        if not publishers[robot].publish(message):
            raise RuntimeError(f"Gazebo publish failed: {robot}")

    origin = last_clock = clock
    last_progress = time.monotonic()
    print("Replaying at 2 Hz by Gazebo simulation clock. Ctrl+C sends zero velocity.", flush=True)
    try:
        for offset, velocities in sampled_schedule(schedule):
            while True:
                current = clock
                if current < last_clock:
                    raise RuntimeError("Gazebo clock reset during replay")
                if current > last_clock:
                    last_clock = current
                    last_progress = time.monotonic()
                if current >= origin + offset:
                    if current - (origin + offset) > 0.25:
                        raise RuntimeError(f"Missed command timing near {offset:.2f} sim seconds")
                    break
                if time.monotonic() - last_progress > 10:
                    raise RuntimeError("Gazebo clock stopped advancing for 10 seconds")
                time.sleep(0.003)
            for robot, values in velocities.items():
                publish(robot, values)
        print("Replay complete", flush=True)
    finally:
        for robot in publishers:
            try:
                publish(robot, ZERO, measure=False)
            except RuntimeError as exc:
                print(exc, file=sys.stderr)
        time.sleep(0.1)
        if timing_probe is not None:
            timing_probe.close()


def interrupt(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--validate", action="store_true", help="check the file without Gazebo")
    mode.add_argument("--send", action="store_true", help="send the commands after checking the target")
    parser.add_argument("--allow-pose-mismatch", action="store_true", help="send from current poses even if they differ from the export")
    parser.add_argument('--instance', default=INSTANCE)
    parser.add_argument('--topic-template', default='/{robot}/cmd_vel')
    parser.add_argument('--clock-topic', default='/world/{instance}/clock')
    parser.add_argument('--pose-topic', default='/world/{instance}/pose/info')
    parser.add_argument('--timing-run-id', default='')
    parser.add_argument('--timing-publish-id', default='')
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, interrupt)
    try:
        expected, schedule = load_motion(args.file)
        if not args.validate:
            timing = dict(run_id=args.timing_run_id, publish_id=args.timing_publish_id) if args.timing_publish_id else None
            gazebo_replay(expected, schedule, args.send, args.allow_pose_mismatch,
                          args.instance, args.topic_template, args.clock_topic, args.pose_topic, timing)
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, KeyError, ValueError, TypeError, RuntimeError) as exc:
        print(f"Replay stopped: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
