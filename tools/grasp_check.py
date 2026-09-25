#!/usr/bin/env python3
"""Runtime acceptance for the grasp chain: perception pose -> GraspBox action."""

# 为什么用动作客户端而不是 `ros2 action send_goal` 加固定坐标：
# 目标位姿必须来自**感知节点当下的输出**——写死坐标只能证明"动作能跑"，
# 证明不了"感知 → 抓取"这条链是通的，而后者才是 M6 要验收的东西。

import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

from warehouse_msgs.action import GraspBox
from warehouse_msgs.msg import BoxDetection

ARM_JOINTS = [f'arm_joint_{index}' for index in range(1, 7)]
MOTION_THRESHOLD_RAD = 0.05


class GraspCheck(Node):
    """Collect a detection pose, then drive the GraspBox action with it."""

    def __init__(self) -> None:
        super().__init__('grasp_check')
        self.detection = None
        self.feedback_states = []
        self.arm_before = {}
        self.arm_after = {}
        self.create_subscription(BoxDetection, '/perception/detections', self._on_detection, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.client = ActionClient(self, GraspBox, '/grasp_box')

    def _on_detection(self, message: BoxDetection) -> None:
        if message.pose_valid and self.detection is None:
            self.detection = message

    def _on_joints(self, message: JointState) -> None:
        positions = {}
        for index, name in enumerate(message.name):
            if name in ARM_JOINTS and index < len(message.position):
                positions[name] = message.position[index]
        if len(positions) == len(ARM_JOINTS):
            if not self.arm_before:
                self.arm_before = dict(positions)
            self.arm_after = positions

    def wait_for_detection(self, timeout_s: float) -> bool:
        """Spin until a valid detection arrives or the timeout expires."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.detection is not None:
                return True
        return False

    def arm_moved(self) -> tuple:
        """Return (moved, max_delta) between the first and last arm state."""
        if not self.arm_before or not self.arm_after:
            return False, 0.0
        deltas = [abs(self.arm_after[name] - self.arm_before.get(name, 0.0))
                  for name in ARM_JOINTS if name in self.arm_after]
        biggest = max(deltas) if deltas else 0.0
        return biggest > MOTION_THRESHOLD_RAD, biggest


def main() -> int:
    """Entry point: run the grasp acceptance and return an exit code."""
    timeout_s = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0
    rclpy.init()
    node = GraspCheck()
    problems = []

    if not node.client.wait_for_server(timeout_sec=30.0):
        print('FAIL  /grasp_box 动作服务器不可用')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    print('PASS  /grasp_box 动作服务器在线')

    if not node.wait_for_detection(timeout_s):
        print(f'FAIL  {timeout_s:.0f}s 内未收到有效检测（感知链路）')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    detection = node.detection
    print(f'PASS  收到检测: label={detection.label} '
          f'pos=({detection.pose.pose.position.x:.3f}, '
          f'{detection.pose.pose.position.y:.3f}, '
          f'{detection.pose.pose.position.z:.3f}) distance={detection.distance_m:.3f} m')

    goal = GraspBox.Goal()
    goal.box_id = detection.box_id
    goal.grasp_pose = detection.pose
    goal.place_target = ''
    goal.dry_run = False

    print('--- 发送抓取目标（真实执行）---')
    send_future = node.client.send_goal_async(goal, feedback_callback=_on_feedback(node))
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=20.0)
    goal_handle = send_future.result()
    if goal_handle is None or not goal_handle.accepted:
        print('FAIL  抓取目标被拒绝')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    print('PASS  目标已被接受')

    result_future = goal_handle.get_result_async()
    deadline = time.monotonic() + 240.0
    while time.monotonic() < deadline and not result_future.done() and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
    if not result_future.done():
        print('FAIL  抓取在 240s 内未返回结果')
        problems.append('抓取超时')
    else:
        result = result_future.result().result
        print(f'--- 结果 --- success={result.success} error_code={result.error_code} '
              f'attempts={result.attempts} message="{result.message}"')
        states = ','.join(node.feedback_states) if node.feedback_states else '(无)'
        print(f'--- 状态机轨迹 --- {states}')
        if not result.success:
            problems.append(f'抓取未成功: {result.message}')
        if not node.feedback_states:
            problems.append('未收到任何 feedback（状态机没有推进）')

    moved, delta = node.arm_moved()
    print(f'--- 机械臂运动 --- 最大关节变化 {delta:.4f} rad（阈值 {MOTION_THRESHOLD_RAD}）')
    if not moved:
        problems.append('机械臂关节几乎没有变化（动作没有真正驱动硬件）')

    node.destroy_node()
    rclpy.shutdown()

    if problems:
        print('M6 抓取验收: FAIL')
        for problem in problems:
            print(f'  - {problem}')
        return 1
    print('M6 抓取验收: PASS（感知 → 规划 → 执行 → 抓空检测 → 抬起 全链路）')
    return 0


def _on_feedback(node: GraspCheck):
    """Build a feedback callback that records state transitions."""
    def callback(feedback_message) -> None:
        state = feedback_message.feedback.state
        if not node.feedback_states or node.feedback_states[-1] != state:
            node.feedback_states.append(state)
            print(f'  反馈: {state} progress={feedback_message.feedback.progress:.2f} '
                  f'opening={feedback_message.feedback.grip_position:.4f}')
    return callback


if __name__ == '__main__':
    sys.exit(main())
