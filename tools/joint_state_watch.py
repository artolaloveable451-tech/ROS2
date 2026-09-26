#!/usr/bin/env python3
"""Watch /joint_states continuity: are the gripper joints present in every frame?"""

# 为什么需要它（M7 的未解缺陷）：
#   夹爪偶发"命令与状态**同时**失效" —— 报错原文是"未收到 gripper_left/right_joint 的关节状态"。
#   这句话把嫌疑从"命令话题丢消息"改判为"joint_state_broadcaster / ros2_control 更新路径
#   周期性停滞"。要证实它，就得逐帧看 /joint_states：
#     * 每帧里两指关节是否出现；
#     * 相邻帧的时间间隔（找空档）；
#     * 关节总数是否稳定（总数变化说明状态接口被摘下/挂上）。
#   必须用**真实订阅者**统计 —— 本机 `ros2 topic hz` 在负载下给过假阴性，已踩过一次。

import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

FINGERS = ('gripper_left_joint', 'gripper_right_joint')
GAP_THRESHOLD_S = 0.1
# 仿真里 /joint_states 约 80 Hz（间隔 ~12 ms）。超过 100 ms 才算空档，避免把抖动当停滞。


class JointStateWatch(Node):
    """Record gaps, missing finger joints, and joint-count changes in /joint_states."""

    def __init__(self) -> None:
        super().__init__('joint_state_watch')
        self.count = 0
        self.missing = 0
        self.last_time = None
        self.max_gap = 0.0
        self.gaps = []
        self.joint_counts = {}
        self.saw_fingers = 0
        self.start = 0.0
        self.create_subscription(JointState, '/joint_states', self._on_joints, 50)

    def _on_joints(self, message: JointState) -> None:
        now = time.monotonic()
        self.count += 1
        total = len(message.name)
        self.joint_counts[total] = self.joint_counts.get(total, 0) + 1
        if all(name in message.name for name in FINGERS):
            self.saw_fingers += 1
        else:
            self.missing += 1
        if self.last_time is not None:
            gap = now - self.last_time
            if gap > GAP_THRESHOLD_S:
                self.gaps.append((round(now - self.start, 2), round(gap, 3)))
            self.max_gap = max(self.max_gap, gap)
        self.last_time = now


def main() -> int:
    """Entry point: watch /joint_states for a window and report continuity."""
    window_s = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    node = JointStateWatch()
    node.start = time.monotonic()
    deadline = node.start + window_s
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)

    print(f'=== /joint_states 连续性（窗口 {window_s:.0f}s）===')
    print(f'  帧数={node.count}  平均 {node.count / window_s:.1f} Hz  '
          f'最大间隔={node.max_gap * 1000:.0f} ms')
    print(f'  含两指关节的帧={node.saw_fingers}  缺少两指关节的帧={node.missing}')
    print(f'  关节数分布={node.joint_counts}')
    if node.gaps:
        print(f'  >{GAP_THRESHOLD_S * 1000:.0f} ms 的空档 {len(node.gaps)} 次，'
              f'前 8 个 (时刻s, 间隔s): {node.gaps[:8]}')
    else:
        print('  没有超过阈值的空档')

    node.destroy_node()
    rclpy.shutdown()
    return 0 if node.missing == 0 and not node.gaps else 1


if __name__ == '__main__':
    sys.exit(main())
