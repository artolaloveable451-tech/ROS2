#!/usr/bin/env python3
"""Measure the gripper's steady state: command vs actual travel, with nothing in it."""

# 为什么必须单独测这个：
#   M6 的抓取判定是"欠程 > 阈值 = 夹住东西"。但实测（空夹）命令 0.028 只走到 0.014，
#   欠程 14 mm —— 也就是说**空夹也有大量欠程**，判据会把"抓空"认成"夹住"。
#   在改判据之前，先把"命令 -> 实际到位"的静态关系量出来：它到底是不是线性的、
#   有没有死区、是否被关节摩擦拖住。这一步不需要 MoveIt，只需要仿真与夹爪控制器。

import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

FINGERS = ('gripper_left_joint', 'gripper_right_joint')
COMMANDS = [0.0, 0.005, 0.010, 0.014, 0.020, 0.028, 0.035, 0.0]


class GripperCheck(Node):
    """Drive the gripper through a command ladder and report the measured travel."""

    def __init__(self) -> None:
        super().__init__('gripper_check')
        self.left = None
        self.right = None
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.publisher = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)

    def _on_joints(self, message: JointState) -> None:
        for name, key in zip(FINGERS, ('left', 'right')):
            if name in message.name:
                value = message.position[message.name.index(name)]
                if key == 'left':
                    self.left = value
                else:
                    self.right = value

    def settle(self, seconds: float) -> None:
        """Spin for a while so the joint state reflects the last command."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def command(self, value: float) -> None:
        """Publish one position command to both fingers."""
        message = Float64MultiArray()
        message.data = [value, value]
        self.publisher.publish(message)

    def travel(self) -> float:
        """Return the mean finger travel, or nan when no joint state has arrived."""
        if self.left is None or self.right is None:
            return float('nan')
        return 0.5 * (self.left + self.right)


def main() -> int:
    """Entry point: run the command ladder and print the steady state."""
    rclpy.init()
    node = GripperCheck()
    node.settle(3.0)
    if node.left is None:
        print('FAIL  收不到 /joint_states（夹爪控制器没起来？）')
        return 1
    print(f'起始位置: left={node.left:.4f} right={node.right:.4f} '
          f'（净开口 {0.34 - node.left - node.right:.4f} m）')
    print('')
    print(f'{"命令":>8} {"实测均值":>10} {"欠程":>10} {"净开口":>10}')
    for value in COMMANDS:
        node.command(value)
        node.settle(1.5)
        measured = node.travel()
        print(f'{value:8.4f} {measured:10.4f} {value - measured:10.4f} '
              f'{0.34 - 2 * measured:10.4f}')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
