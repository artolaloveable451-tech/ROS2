#!/usr/bin/env python3
"""
分指诊断：给夹爪两指分别下命令，看是哪一指不响应。

为什么需要它：
    夹爪预热实测"左指走 0.028 m、右指 0 m"，而 0.028 正好是命令 0.056 的一半，
    历史日志里那个"半行程空夹 0.2840"= 0.340 − 0.028 就是同一件事。
    但故障是间歇的（有时两指都走，开口 0.2280），所以必须能把两指拆开单独下命令：
      · 两指都响应单指命令  -> 命令通道没问题，问题在"同时下发"
      · 只有一指响应        -> 那一指的关节/物理本身有问题
"""

import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

LEFT = 'gripper_left_joint'
RIGHT = 'gripper_right_joint'
HALF = 0.028
FULL = 0.056


class GripperProbe(Node):
    """Probe each finger separately and report per-finger travel."""

    def __init__(self) -> None:
        super().__init__('gripper_probe')
        self.left = None
        self.right = None
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.publisher = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)

    def _on_joints(self, message: JointState) -> None:
        for name, key in ((LEFT, 'left'), (RIGHT, 'right')):
            if name in message.name:
                value = float(message.position[message.name.index(name)])
                setattr(self, key, value)

    def ready(self) -> bool:
        return self.left is not None and self.right is not None

    def command(self, left: float, right: float) -> None:
        message = Float64MultiArray()
        message.data = [float(left), float(right)]
        self.publisher.publish(message)

    def settle(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def phase(self, label: str, left: float, right: float, seconds: float = 2.0) -> None:
        before_l, before_r = self.left, self.right
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.command(left, right)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.settle(0.4)
        moved_l = abs((self.left or 0.0) - (before_l or 0.0))
        moved_r = abs((self.right or 0.0) - (before_r or 0.0))
        print(f'{label:28s} 命令=({left:.3f},{right:.3f}) '
              f'位置=({self.left:.4f},{self.right:.4f}) '
              f'行程=({moved_l:.4f},{moved_r:.4f})')


def main() -> int:
    rclpy.init()
    node = GripperProbe()
    deadline = time.monotonic() + 15.0
    while not node.ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.ready():
        print('FAIL  收不到两指关节状态（/joint_states）')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print(f'起始位置 left={node.left:.4f} right={node.right:.4f}')
    node.phase('① 全开归位', 0.0, 0.0)
    node.phase('② 两指同下 0.028', HALF, HALF)
    node.phase('③ 回全开', 0.0, 0.0)
    node.phase('④ 只动左指 0.028', HALF, 0.0)
    node.phase('⑤ 回全开', 0.0, 0.0)
    node.phase('⑥ 只动右指 0.028', 0.0, HALF)
    node.phase('⑦ 回全开', 0.0, 0.0)
    node.phase('⑧ 两指同下 0.056', FULL, FULL)
    node.phase('⑨ 回全开', 0.0, 0.0)
    node.phase('⑩ 再同下 0.056', FULL, FULL)

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
