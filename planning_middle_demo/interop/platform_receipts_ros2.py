"""Optional ROS 2 task receipts; imported only by ROS communication entry points."""

import json
import time
import uuid

import fleet
from platform_receipts import (communication_options, encode_message,
                               receipt_topics, validate_command)


def _ros_node(name):
    try:
        import rclpy
        from std_msgs.msg import String
    except ImportError as exc:
        raise ValueError('ROS 2 通信需要在已加载 ROS 2 环境的 Python 中运行（rclpy、std_msgs）') from exc
    owns_context = not rclpy.ok()
    if owns_context:
        rclpy.init(args=[])
    try:
        node = rclpy.create_node(name + '_' + uuid.uuid4().hex[:8])
    except Exception:
        if owns_context:
            rclpy.shutdown()
        raise
    return rclpy, String, node, owns_context


class RosReceiptTransport:
    """Task-level JSON on ROS String topics; independent of cmd_vel."""
    parallel = False

    def __init__(self, robot_numbers, timeout=3.0, retries=1, namespace=None):
        communication_options(timeout, retries)
        topics = {fleet.pid_of(no): receipt_topics(no, namespace) for no in robot_numbers}
        self.ros, self.String, self.node, self.owns_context = _ros_node('platform_receipt_bridge')
        self.timeout, self.retries = timeout, retries
        self.replies, self.publishers, self.subscriptions = {}, {}, []
        self.pending_key = None
        for worker_id, (commands, feedback) in topics.items():
            self.publishers[worker_id] = self.node.create_publisher(self.String, commands, 10)
            self.subscriptions.append(self.node.create_subscription(
                self.String, feedback, self._on_reply, 10))

    def _on_reply(self, message):
        try:
            reply = json.loads(message.data)
            if (isinstance(reply, dict) and isinstance(reply.get('run_id'), str)
                    and isinstance(reply.get('command_id'), str)
                    and (reply['run_id'], reply['command_id']) == self.pending_key):
                self.replies[(reply['run_id'], reply['command_id'])] = reply
        except (ValueError, TypeError):
            pass

    def exchange(self, wire):
        command = validate_command(wire)
        publisher = self.publishers.get(command['worker_id'])
        if publisher is None:
            raise ValueError('未配置 ROS 平台：' + command['worker_id'])
        message = self.String()
        message.data = encode_message(wire).decode('utf-8').rstrip('\n')
        key = (wire['run_id'], command['command_id'])
        self.pending_key = key
        self.replies.pop(key, None)
        for _ in range(self.retries + 1):
            deadline = time.monotonic() + self.timeout
            sent = False
            while self.ros.ok() and time.monotonic() < deadline:
                if not sent and publisher.get_subscription_count():
                    publisher.publish(message)
                    sent = True
                self.ros.spin_once(self.node, timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
                if key in self.replies:
                    return self.replies.pop(key)
        raise TimeoutError('未收到平台回执：' + command['worker_id'])

    def close(self):
        self.node.destroy_node()
        if self.owns_context and self.ros.ok():
            self.ros.shutdown()


def run_ros_agent(agent, robot_no, namespace=None):
    commands, feedback = receipt_topics(robot_no, namespace)
    ros, message_type, node, owns_context = _ros_node('platform_agent_' + str(robot_no))
    publisher = node.create_publisher(message_type, feedback, 10)

    def receive(message):
        try:
            reply = agent.receive(json.loads(message.data))
        except (ValueError, KeyError, TypeError) as exc:
            node.get_logger().warning(str(exc))
            return
        response = message_type()
        response.data = encode_message(reply).decode('utf-8').rstrip('\n')
        publisher.publish(response)
        node.get_logger().info('%s %s：收到' % (agent.worker_id, reply['command_id']))

    subscription = node.create_subscription(message_type, commands, receive, 10)
    node.get_logger().info('接收 %s；回传 %s' % (commands, feedback))
    try:
        ros.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        if owns_context and ros.ok():
            ros.shutdown()
