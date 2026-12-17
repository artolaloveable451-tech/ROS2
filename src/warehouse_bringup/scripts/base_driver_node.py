#!/usr/bin/env python3
"""ROS 2 node: mecanum base driver (cmd_vel to wheels, joints + IMU to odometry)."""

# 职责边界：本节点是"底盘抽象层"——上层只认 /cmd_vel 与 /odom，
# 下面接的是仿真控制器（gz_ros2_control）还是真机电机驱动，它不关心。
# 运动学在 warehouse_bringup.kinematics 里，纯函数、可单测。

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster

from warehouse_bringup.kinematics import (
    MecanumGeometry,
    integrate_pose,
    twist_to_wheel_speeds,
    wheel_speeds_to_twist,
    yaw_to_quaternion,
)

DEFAULT_WHEEL_JOINTS = [
    'front_left_wheel_joint',
    'front_right_wheel_joint',
    'rear_left_wheel_joint',
    'rear_right_wheel_joint',
]


class BaseDriver(Node):
    """Turn /cmd_vel into wheel commands and wheel motion into /odom."""

    def __init__(self) -> None:
        super().__init__('base_driver')

        self.declare_parameter('wheel_radius', 0.075)
        self.declare_parameter('half_base_x', 0.15)
        self.declare_parameter('half_base_y', 0.20)
        self.declare_parameter('max_wheel_speed', 30.0)
        self.declare_parameter('wheel_joints', DEFAULT_WHEEL_JOINTS)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('wheel_command_topic', '/wheel_velocity_controller/commands')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('odom_position_stddev', 0.01)
        self.declare_parameter('odom_yaw_stddev', 0.02)
        self.declare_parameter('cmd_vel_timeout_s', 0.5)
        # 偏航角速度的来源。M8 实测教训：麦轮在 DART 下只有各向同性摩擦，
        # 原地转向时四个轮子必须侧向擦地，**轮速积分的 yaw 会系统性漂移**
        # （实测一次任务后 AMCL 自认 (1.47, 1.07)、Gazebo 真值 (2.60, 2.46)，
        # 差 1.8 m；而在取货点只有 0.08 m —— 漂移就发生在持箱行驶的转向段）。
        # 陀螺仪直接测偏航角速度，不受打滑影响，故默认优先用它。
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('imu_topic', '/imu/data_raw')
        self.declare_parameter('imu_timeout_s', 0.5)

        self._geometry = MecanumGeometry(
            wheel_radius=float(self.get_parameter('wheel_radius').value),
            half_base_x=float(self.get_parameter('half_base_x').value),
            half_base_y=float(self.get_parameter('half_base_y').value),
            max_wheel_speed=float(self.get_parameter('max_wheel_speed').value),
        )
        self._wheel_joints = list(self.get_parameter('wheel_joints').value)
        self._odom_frame = str(self.get_parameter('odom_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._cmd_timeout = float(self.get_parameter('cmd_vel_timeout_s').value)
        self._position_stddev = float(self.get_parameter('odom_position_stddev').value)
        self._yaw_stddev = float(self.get_parameter('odom_yaw_stddev').value)
        self._use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self._imu_topic = str(self.get_parameter('imu_topic').value)
        self._imu_timeout = float(self.get_parameter('imu_timeout_s').value)

        self._wheel_command_publisher = self.create_publisher(
            Float64MultiArray, str(self.get_parameter('wheel_command_topic').value), 10)
        self._odom_publisher = self.create_publisher(
            Odometry, str(self.get_parameter('odom_topic').value), 10)
        self._tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            Twist, str(self.get_parameter('cmd_vel_topic').value), self._on_cmd_vel, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        self.create_subscription(Imu, self._imu_topic, self._on_imu, 10)

        # 状态：指令、测量、位姿
        self._commanded_twist = (0.0, 0.0, 0.0)
        self._measured_twist = (0.0, 0.0, 0.0)
        self._last_cmd_time = None
        self._pose = (0.0, 0.0, 0.0)
        self._last_integration_time = self.get_clock().now()
        self._imu_yaw_rate = 0.0
        self._last_imu_time = None

        publish_rate = float(self.get_parameter('publish_rate').value)
        self.create_timer(1.0 / publish_rate, self._publish_odometry)
        self.get_logger().info(
            f'base_driver 已启动：轮半径={self._geometry.wheel_radius} '
            f'半轴距=({self._geometry.half_base_x}, {self._geometry.half_base_y})')

    def _on_cmd_vel(self, message: Twist) -> None:
        """Translate a body twist into four wheel velocity commands."""
        self._commanded_twist = (message.linear.x, message.linear.y, message.angular.z)
        self._last_cmd_time = self.get_clock().now()

        speeds = twist_to_wheel_speeds(
            message.linear.x, message.linear.y, message.angular.z, self._geometry)
        command = Float64MultiArray()
        command.data = [float(speed) for speed in speeds]
        self._wheel_command_publisher.publish(command)

    def _on_joint_states(self, message: JointState) -> None:
        """Convert measured wheel velocities into the measured body twist."""
        try:
            indices = [message.name.index(name) for name in self._wheel_joints]
        except ValueError:
            return          # 关节还没全部上报，先不更新（常见于启动瞬间）
        velocities = [message.velocity[index] for index in indices]
        self._measured_twist = wheel_speeds_to_twist(*velocities, geometry=self._geometry)

    def _on_imu(self, message: Imu) -> None:
        """
        Keep the latest gyro yaw rate.

        imu_link 与 base_link 同向（无安装旋转），故 angular_velocity.z 就是车体偏航角速度。
        """
        self._imu_yaw_rate = float(message.angular_velocity.z)
        self._last_imu_time = self.get_clock().now()

    def _yaw_rate(self, now) -> tuple:
        """Return (yaw_rate, from_imu): gyro when fresh, else wheel-based."""
        if self._use_imu_yaw and self._last_imu_time is not None:
            age = (now - self._last_imu_time).nanoseconds / 1e9
            if age <= self._imu_timeout:
                return self._imu_yaw_rate, True
        return self._measured_twist[2], False

    def _cmd_is_fresh(self) -> bool:
        if self._last_cmd_time is None:
            return False
        age = (self.get_clock().now() - self._last_cmd_time).nanoseconds / 1e9
        return age <= self._cmd_timeout

    def _publish_odometry(self) -> None:
        """Integrate the measured twist and publish /odom plus the TF."""
        now = self.get_clock().now()
        dt = (now - self._last_integration_time).nanoseconds / 1e9
        self._last_integration_time = now

        vx, vy = self._measured_twist[0], self._measured_twist[1]
        yaw_rate, from_imu = self._yaw_rate(now)
        self._pose = integrate_pose(*self._pose, vx, vy, yaw_rate, dt)
        x, y, yaw = self._pose
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        stamp = now.to_msg()

        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = self._odom_frame
        odometry.child_frame_id = self._base_frame
        odometry.pose.pose.position.x = x
        odometry.pose.pose.position.y = y
        odometry.pose.pose.orientation.x = qx
        odometry.pose.pose.orientation.y = qy
        odometry.pose.pose.orientation.z = qz
        odometry.pose.pose.orientation.w = qw
        odometry.twist.twist.linear.x = vx
        odometry.twist.twist.linear.y = vy
        odometry.twist.twist.angular.z = yaw_rate
        # 轮式里程计主要误差来自打滑：侧向与偏航给更大的方差，让 EKF 知道该信谁。
        # 偏航取自陀螺仪时按实测残差收小（陀螺仪不受轮子打滑影响）。
        yaw_stddev = self._yaw_stddev * (0.25 if from_imu else 1.0)
        for index in (0, 7):
            odometry.pose.covariance[index] = self._position_stddev ** 2
        odometry.pose.covariance[14] = 1e6          # z 不可观测
        odometry.pose.covariance[21] = 1e6          # roll 不可观测
        odometry.pose.covariance[28] = 1e6          # pitch 不可观测
        odometry.pose.covariance[35] = yaw_stddev ** 2
        odometry.twist.covariance[0] = self._position_stddev ** 2
        odometry.twist.covariance[7] = self._position_stddev ** 2
        odometry.twist.covariance[35] = yaw_stddev ** 2
        self._odom_publisher.publish(odometry)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self._odom_frame
        transform.child_frame_id = self._base_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(transform)


def main(args=None) -> None:
    """Entry point: run the base driver until interrupted."""
    rclpy.init(args=args)
    node = BaseDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
