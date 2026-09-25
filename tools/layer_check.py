#!/usr/bin/env python3
"""Report which stack layers actually publish, measured from a real subscriber."""

# 为什么不用 `ros2 topic hz` 当判据：本机在合并负载下它给过假阴性
# （明明有数据却报"无数据"），已骗过一次。真实订阅者计数才是权威证据。

import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState

from warehouse_msgs.msg import BoxDetection

TOPICS = [
    ('/clock', Clock, False),
    ('/joint_states', JointState, False),
    ('/odom', Odometry, False),
    ('/camera/color/image_raw', Image, True),
    ('/perception/detections', BoxDetection, False),
]


class LayerCheck(Node):
    """Count messages per topic over a fixed window."""

    def __init__(self) -> None:
        super().__init__('layer_check')
        self.counts = {}
        for topic, message_type, is_sensor in TOPICS:
            self.counts[topic] = 0
            qos = qos_profile_sensor_data if is_sensor else 10
            self.create_subscription(message_type, topic, self._make_callback(topic), qos)

    def _make_callback(self, topic: str):
        def callback(_message) -> None:
            self.counts[topic] += 1
        return callback

    def measure(self, window_s: float) -> None:
        """Spin for the given window, accumulating counts."""
        deadline = time.monotonic() + window_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)


def main() -> int:
    """Entry point: measure and report; return 1 if any layer is silent."""
    window_s = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    rclpy.init()
    node = LayerCheck()
    node.measure(window_s)

    print(f'=== 分层探针（订阅者侧，窗口 {window_s:.0f}s）===')
    silent = []
    for topic, _message_type, _is_sensor in TOPICS:
        count = node.counts[topic]
        rate = count / window_s
        mark = 'OK  ' if count > 0 else 'DEAD'
        print(f'  {mark} {topic:32s} {count:5d} 条   {rate:6.2f} Hz')
        if count == 0:
            silent.append(topic)

    node.destroy_node()
    rclpy.shutdown()

    if silent:
        print('无数据的层: ' + ', '.join(silent))
        return 1
    print('所有层都有数据')
    return 0


if __name__ == '__main__':
    sys.exit(main())
