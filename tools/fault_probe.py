#!/usr/bin/env python3
"""Drive one GraspBox goal and judge the outcome against an expected result."""

# 为什么抓取验收脚本不能直接复用（tools/grasp_check.py）：
#   M7 的故障注入里，"抓空/超时"的**正确行为就是失败** —— 用"必须成功"的客户端去验收，
#   会把受控失败判成不通过。本探针因此把"期望结果"作为参数：可以是 success，
#   也可以是某个 error_code（见 warehouse_msgs/action/GraspBox.action）。
#
# 用法:
#   fault_probe.py success [超时秒] [捕获后延迟秒]   期望抓取成功
#   fault_probe.py 4|2 [超时秒] [捕获后延迟秒]       期望以 error_code=4 或 2 受控失败
#
# 第三个参数是**故障注入窗口**：探针捕获到目标位姿后先等这么久再发目标，
# 让注入脚本有时间把箱子挪走（否则"抓空"场景会因为位姿与实物同时变化而测不到抓空，
# 变成测"目标太远规划失败"—— 那是另一回事）。
#
# 位姿来源：优先用 /perception/detections 的实时输出（与真实链路一致）；
# 感知若长时间没有输出（例如目标已被移走），退回一个合成位姿继续测 —— 否则"抓空"场景
# 会因为"根本检测不到箱子"而卡在等检测上，测不到夹爪的抓空判定。

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node

from warehouse_msgs.action import GraspBox
from warehouse_msgs.msg import BoxDetection

DETECTION_TIMEOUT_S = 25.0
SYNTHETIC_POSITION = (0.468, 0.0, 0.300)


def grasp_quaternion(point) -> tuple:
    """Return the grasp orientation for a target: tool Z = approach, tool X = world down."""
    approach = (point[0], point[1], 0.0)
    norm = math.sqrt(approach[0] ** 2 + approach[1] ** 2)
    if norm < 1e-9:
        return 0.0, 0.0, 0.0, 1.0
    z_axis = (approach[0] / norm, approach[1] / norm, 0.0)
    x_axis = (0.0, 0.0, -1.0)
    y_axis = (z_axis[1] * x_axis[2] - z_axis[2] * x_axis[1],
              z_axis[2] * x_axis[0] - z_axis[0] * x_axis[2],
              z_axis[0] * x_axis[1] - z_axis[1] * x_axis[0])
    matrix = [[x_axis[0], y_axis[0], z_axis[0]],
              [x_axis[1], y_axis[1], z_axis[1]],
              [x_axis[2], y_axis[2], z_axis[2]]]
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0.0:
        s = (trace + 1.0) ** 0.5 * 2.0
        q = ((matrix[2][1] - matrix[1][2]) / s, (matrix[0][2] - matrix[2][0]) / s,
             (matrix[1][0] - matrix[0][1]) / s, 0.25 * s)
    elif matrix[0][0] > matrix[1][1] and matrix[0][0] > matrix[2][2]:
        s = (1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) ** 0.5 * 2.0
        q = (0.25 * s, (matrix[0][1] + matrix[1][0]) / s,
             (matrix[0][2] + matrix[2][0]) / s, (matrix[2][1] - matrix[1][2]) / s)
    elif matrix[1][1] > matrix[2][2]:
        s = (1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) ** 0.5 * 2.0
        q = ((matrix[0][1] + matrix[1][0]) / s, 0.25 * s,
             (matrix[1][2] + matrix[2][1]) / s, (matrix[0][2] - matrix[2][0]) / s)
    else:
        s = (1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) ** 0.5 * 2.0
        q = ((matrix[0][2] + matrix[2][0]) / s, (matrix[1][2] + matrix[2][1]) / s,
             0.25 * s, (matrix[1][0] - matrix[0][1]) / s)
    norm = sum(value * value for value in q) ** 0.5
    return tuple(value / norm for value in q)


class FaultProbe(Node):
    """Collect a target pose (or synthesise one), then judge the GraspBox outcome."""

    def __init__(self) -> None:
        super().__init__('fault_probe')
        self.detection = None
        self.states = []
        self.create_subscription(BoxDetection, '/perception/detections', self._on_detection, 10)
        self.client = ActionClient(self, GraspBox, '/grasp_box')

    def _on_detection(self, message: BoxDetection) -> None:
        if message.pose_valid:
            self.detection = message

    def wait_for_detection(self, timeout_s: float) -> bool:
        """Spin until a detection arrives or the timeout expires."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.detection is not None:
                return True
        return False

    def target_pose(self) -> PoseStamped:
        """Return the live detection pose, or a synthetic one when nothing is detected."""
        point = SYNTHETIC_POSITION
        if self.detection is not None:
            pose = self.detection.pose
            return pose
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = point
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = grasp_quaternion(point)
        return pose


def main() -> int:
    """Entry point: send one goal and compare the outcome with the expectation."""
    expected = sys.argv[1] if len(sys.argv) > 1 else 'success'
    result_timeout_s = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
    delay_before_goal_s = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    accepted_codes = expected.split('|')

    rclpy.init()
    node = FaultProbe()
    if not node.client.wait_for_server(timeout_sec=30.0):
        print('FAIL  /grasp_box 动作服务器不可用')
        return 1

    detected = node.wait_for_detection(DETECTION_TIMEOUT_S)
    pose = node.target_pose()
    source = '感知' if detected else '合成（感知无输出）'
    print(f'目标位姿来源={source} 位置=({pose.pose.position.x:.3f}, '
          f'{pose.pose.position.y:.3f}, {pose.pose.position.z:.3f})')
    if delay_before_goal_s > 0.0:
        print(f'注入窗口：等待 {delay_before_goal_s:.0f}s 后再发目标（期间可挪动目标物）')
        deadline = time.monotonic() + delay_before_goal_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)

    goal = GraspBox.Goal()
    goal.box_id = 'blue_tote_01'
    goal.grasp_pose = pose
    goal.place_target = ''
    goal.dry_run = False

    send_future = node.client.send_goal_async(goal, feedback_callback=_on_feedback(node))
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=20.0)
    handle = send_future.result()
    if handle is None or not handle.accepted:
        print('FAIL  目标被拒绝（服务端未接受请求）')
        return 1

    result_future = handle.get_result_async()
    deadline = time.monotonic() + result_timeout_s
    while time.monotonic() < deadline and not result_future.done() and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
    if not result_future.done():
        print(f'FAIL  {result_timeout_s:.0f}s 内未返回结果（挂死 = 容错缺失）')
        return 1

    result = result_future.result().result
    print(f'--- 结果 --- success={result.success} error_code={result.error_code} '
          f'attempts={result.attempts} message="{result.message}"')
    print(f'--- 状态机轨迹 --- {",".join(node.states) if node.states else "(无反馈)"}')

    if not node.states:
        print('FAIL  未收到任何 feedback（状态机没有推进）')
        return 1

    if expected == 'success':
        if result.success:
            print('PASS  期望成功且成功')
            return 0
        print(f'FAIL  期望成功，实际失败 error_code={result.error_code}')
        return 1

    if expected == 'controlled':
        # "受控"判定：返回了结果（没有挂死）、状态机完整推进、且若非成功则给出了错误码。
        # PDF §8 的措辞是"按预期恢复**或安全失败**并给出 error_code"，两种都算达标。
        if result.success:
            print('PASS  受控结果：成功恢复')
            return 0
        if result.error_code == 0:
            print('FAIL  受控结果：失败但没有给出错误码')
            return 1
        print(f'PASS  受控结果：安全失败并给出 error_code={result.error_code}')
        return 0

    if result.success:
        print(f'FAIL  期望以 error_code={expected} 失败，实际却成功了')
        return 1
    if str(result.error_code) not in accepted_codes:
        print(f'FAIL  期望 error_code∈{{{expected}}}，实际 {result.error_code}')
        return 1
    print(f'PASS  期望的受控失败已发生（error_code={result.error_code}）')
    return 0


def _on_feedback(node: FaultProbe):
    """Build a feedback callback that records state transitions."""
    def callback(feedback_message) -> None:
        state = feedback_message.feedback.state
        if not node.states or node.states[-1] != state:
            node.states.append(state)
            print(f'  反馈: {state} progress={feedback_message.feedback.progress:.2f} '
                  f'开口={feedback_message.feedback.grip_position:.4f}')
    return callback


if __name__ == '__main__':
    sys.exit(main())
