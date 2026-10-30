#!/usr/bin/env python3
"""Print one line of gripper state: opening, left finger, right finger."""

# 为什么必须被动只读（本文件的唯一行为约束）：
#   这段读数要当**物证**用，所以脚本只能观察、不能施力。一旦它往
#   /gripper_controller/commands 发哪怕一条消息，测量动作本身就改变了被测量对象：
#   夹爪可能因此松开或收紧，"任务结束时开口到底多大"这个事实当场被抹掉，物证二的
#   结论也就不成立了。因此本文件只订 /joint_states，不建任何 publisher，不调任何
#   服务或动作，全程不写话题。
#
# 为什么最多等 2 秒就收手：
#   验收脚本在 kill 仿真**之前**调它，必须秒级返回。仿真里 /joint_states 约 80 Hz
#   （见 tools/joint_state_watch.py 的实测），2 秒足够收到上百帧；2 秒还没收到，说明
#   链路真的断了，再等只是拖长验收。拿不到数据一律走退出码 1，把"读数缺失"与
#   "读到开口"两种结果分开，由调用方决定记 WARN 还是记 FAIL。
#
# 开口公式与 tools/stall_monitor.py 完全一致（同一常量、同一式子）：
#   开口 = 0.34 - (gripper_left_joint + gripper_right_joint)
#   两指位置是"每指行程"，全开时两指各 0，开口 0.3400；载箱时两指被箱壁顶住，
#   实测 0.3040~0.3057；箱子掉了以后指爪一路收到空夹位，实测 0.2280~0.2840。
#   wsl_task_smoke.sh 取 0.30 作分界，正是踩在 0.2840 与 0.3040 之间。

import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

GRIPPER = ('gripper_left_joint', 'gripper_right_joint')
GRIPPER_OPEN_GAP = 0.34
WAIT_TIMEOUT_S = 2.0


class GripperState(Node):
    """Collect one reading of both gripper finger joints."""

    def __init__(self) -> None:
        super().__init__('gripper_state')
        self.fingers = {}
        # 只订状态，不建 publisher：见文件头"为什么必须被动只读"。
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)

    def _on_joints(self, message: JointState) -> None:
        """Record the two finger positions carried by one JointState frame."""
        for name in GRIPPER:
            if name in message.name:
                idx = message.name.index(name)
                if idx < len(message.position):
                    self.fingers[name] = message.position[idx]

    def both_seen(self) -> bool:
        """Return True once both finger joints have been observed."""
        return all(name in self.fingers for name in GRIPPER)

    def opening(self) -> float:
        """Return the opening in metres, same formula as tools/stall_monitor.py."""
        return GRIPPER_OPEN_GAP - (self.fingers[GRIPPER[0]] + self.fingers[GRIPPER[1]])


def main() -> int:
    """Wait up to WAIT_TIMEOUT_S for /joint_states, then print one line."""
    rclpy.init()
    node = GripperState()
    deadline = time.monotonic() + WAIT_TIMEOUT_S
    while not node.both_seen() and time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
    if node.both_seen():
        left = node.fingers[GRIPPER[0]]
        right = node.fingers[GRIPPER[1]]
        print('开口=%.4f 左=%.6f 右=%.6f' % (node.opening(), left, right), flush=True)
        node.destroy_node()
        rclpy.shutdown()
        return 0
    print('开口=n/a 左=n/a 右=n/a', flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 1


if __name__ == '__main__':
    sys.exit(main())
