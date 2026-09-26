"""Drive a small sinusoidal arm trajectory so /joint_states continuity can be watched."""

# 为什么需要它：M7 的"夹爪偶发零行程"一直没定位。本轮先测了"空闲 vs 底盘运动"，
# 结果显示运动时反而最干净（78 Hz、0 空档），于是排除了负载因素；但**抓取失败时正在动的是机械臂**，
# 而不是底盘 —— 所以必须补一次"空闲 vs 机械臂轨迹执行"的对照，条件才算对上。

import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['arm_joint_1', 'arm_joint_2', 'arm_joint_3',
          'arm_joint_4', 'arm_joint_5', 'arm_joint_6']
# 非奇点准备姿态（与 grasp_action_server 的 ready group_state 同源）
READY = [0.0, 0.2, 1.2, 0.0, -0.4, 0.0]


class ArmWiggle(Node):
    """Publish a repeating single-joint sinusoid on /arm_controller/joint_trajectory."""

    def __init__(self) -> None:
        super().__init__('arm_wiggle')
        self.publisher = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.start = time.monotonic()
        self.create_timer(0.05, self._tick)

    def _tick(self) -> None:
        elapsed = time.monotonic() - self.start
        message = JointTrajectory()
        message.joint_names = JOINTS
        point = JointTrajectoryPoint()
        point.positions = [READY[0] + 0.25 * math.sin(2.0 * math.pi * 0.2 * elapsed)] + READY[1:]
        point.velocities = [0.0] * len(JOINTS)
        point.time_from_start = Duration(sec=0, nanosec=100000000)
        message.points = [point]
        self.publisher.publish(message)


def main() -> int:
    """Publish the wiggle for the requested number of seconds."""
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    rclpy.init()
    node = ArmWiggle()
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.02)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
