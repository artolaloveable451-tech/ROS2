#!/usr/bin/env python3
"""Name the exact reason MoveIt rejects the grasp pre-pose (IK vs collision vs bounds)."""

# 为什么需要这个探针（M6 的教训）：
#   规划器只说 "Invalid goal state"，IK 只说 -31 —— "不可达"三个字把**位置够不到**、
#   **姿态转不过去**、**解本身在碰撞**三件事混成一件，而三者的修法完全不同。
#   本探针把抓取节点实际会发的两个位姿拿出来，逐个：
#     1) 关掉碰撞检查求 IK  -> 位姿在运动学上到底有没有解
#     2) 对解调 /check_state_validity -> MoveIt 会**点名**是哪对连杆在撞，或是不是越限位
#     3) 打开碰撞检查再求一次 -> 看它能不能自己找到无碰撞解
#
# 必须跑在完整栈里（仿真 + move_group 同时在线）：只有 base_link 的 TF 存在时
# /compute_ik 才会进入运动学求解，否则会返回与输入无关的 -21（FRAME_TRANSFORM_FAILURE）。

import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK, GetStateValidity
from rclpy.node import Node

from warehouse_msgs.msg import BoxDetection

ARM_JOINTS = [f'arm_joint_{index}' for index in range(1, 7)]
SUCCESS = 1
TOOL_STAND_OFF = 0.058
APPROACH_RETREAT = 0.10


def z_axis_of(orientation) -> tuple:
    """Return the Z axis of a quaternion orientation."""
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    return (2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y))


def x_axis_of(orientation) -> tuple:
    """Return the X axis of a quaternion orientation."""
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    return (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + z * w), 2.0 * (x * z - y * w))


def pose_at(point, quaternion) -> PoseStamped:
    """Build a PoseStamped in base_link from a point and a quaternion."""
    pose = PoseStamped()
    pose.header.frame_id = 'base_link'
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = point
    (pose.pose.orientation.x, pose.pose.orientation.y,
     pose.pose.orientation.z, pose.pose.orientation.w) = quaternion
    return pose


def shifted(pose: PoseStamped, distance: float) -> PoseStamped:
    """Return a copy of the pose moved along its own Z axis (approach direction)."""
    axis = z_axis_of(pose.pose.orientation)
    return pose_at((pose.pose.position.x + distance * axis[0],
                    pose.pose.position.y + distance * axis[1],
                    pose.pose.position.z + distance * axis[2]),
                   (pose.pose.orientation.x, pose.pose.orientation.y,
                    pose.pose.orientation.z, pose.pose.orientation.w))


class GraspProbe(Node):
    """Test the two grasp poses and report MoveIt's own verdict on each."""

    def __init__(self) -> None:
        super().__init__('ik_probe')
        self.detection = None
        self.create_subscription(BoxDetection, '/perception/detections', self._on_detection, 10)
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.validity_client = self.create_client(GetStateValidity, '/check_state_validity')

    def _on_detection(self, message: BoxDetection) -> None:
        if message.pose_valid and self.detection is None:
            self.detection = message

    def wait_for_detection(self, timeout_s: float) -> bool:
        """Spin until a valid detection arrives."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.detection is not None:
                return True
        return False

    def call(self, client, request, timeout_s: float = 20.0):
        """Send one service request and return its response, or None on timeout."""
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_s)
        if not future.done() or future.result() is None:
            return None
        return future.result()

    def solve_ik(self, pose: PoseStamped, seed, avoid_collisions: bool):
        """Return (error_code, joint_positions_or_None)."""
        request = GetPositionIK.Request()
        request.ik_request.group_name = 'arm'
        request.ik_request.ik_link_name = 'tool0'
        request.ik_request.avoid_collisions = avoid_collisions
        request.ik_request.pose_stamped = pose
        request.ik_request.timeout.sec = 2
        request.ik_request.robot_state.joint_state.name = list(ARM_JOINTS)
        request.ik_request.robot_state.joint_state.position = list(seed)
        response = self.call(self.ik_client, request)
        if response is None:
            return None, None
        solution = response.solution.joint_state
        found = dict(zip(solution.name, solution.position))
        values = [found[name] for name in ARM_JOINTS if name in found]
        return response.error_code.val, (values if len(values) == len(ARM_JOINTS) else None)

    def report_validity(self, positions) -> None:
        """Print MoveIt's verdict on a state: collision pairs or bounds violations."""
        request = GetStateValidity.Request()
        request.group_name = 'arm'
        request.robot_state.joint_state.name = list(ARM_JOINTS)
        request.robot_state.joint_state.position = list(positions)
        response = self.call(self.validity_client, request)
        if response is None:
            print('  /check_state_validity 无响应')
            return
        print(f'  /check_state_validity -> valid={response.valid}')
        for contact in response.contacts:
            print(f'      碰撞: {contact.contact_body_1} <-> {contact.contact_body_2}')
        if not response.contacts and not response.valid:
            print('      （无碰撞接触，说明是越限位/路径约束导致的非法）')


def main() -> int:
    """Entry point: name the reason the grasp poses are rejected."""
    rclpy.init()
    node = GraspProbe()
    if not node.ik_client.wait_for_service(timeout_sec=30.0):
        print('FAIL  /compute_ik 不可用')
        return 1
    if not node.validity_client.wait_for_service(timeout_sec=30.0):
        print('FAIL  /check_state_validity 不可用')
        return 1
    if not node.wait_for_detection(90.0):
        print('FAIL  90 s 内没拿到检测')
        return 1

    surface = node.detection.pose
    print(f'检测表面点: ({surface.pose.position.x:.4f}, {surface.pose.position.y:.4f}, '
          f'{surface.pose.position.z:.4f})')
    print(f'工具Z轴(接近方向): {tuple(round(v, 4) for v in z_axis_of(surface.pose.orientation))}')
    print(f'工具X轴(应朝下):   {tuple(round(v, 4) for v in x_axis_of(surface.pose.orientation))}')
    print('')

    seed = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    tool_pose = shifted(surface, -TOOL_STAND_OFF)
    for label, pose in (('工具目标', tool_pose),
                        ('预抓取', shifted(tool_pose, -APPROACH_RETREAT))):
        point = pose.pose.position
        print(f'=== {label} ({point.x:.3f}, {point.y:.3f}, {point.z:.3f}) ===')
        code, values = node.solve_ik(pose, seed, avoid_collisions=False)
        print(f'  IK(不做碰撞检查) -> {code}')
        if values is None:
            print('  拿不到解，无法继续查碰撞')
            continue
        print(f'  解: {[round(value, 3) for value in values]}')
        node.report_validity(values)
        checked_code, checked = node.solve_ik(pose, seed, avoid_collisions=True)
        print(f'  IK(带碰撞检查) -> {checked_code}')
        if checked is not None:
            print(f'  解: {[round(value, 3) for value in checked]}')
            node.report_validity(checked)
    return 0


if __name__ == '__main__':
    sys.exit(main())
