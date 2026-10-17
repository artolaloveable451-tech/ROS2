"""
M8 送达段卡死监视器：把"卡住那一刻"的输入输出全部留下来。

为什么要它：送达段失败时 nav2 只给出一句 "Failed to make progress"，
无法区分"底盘根本没转""局部代价地图被自遮挡污染""进度判据太严"。本监视器
每秒记录 /cmd_vel、/odom、/amcl_pose、四轮实际转速、夹爪两指位置与出力，以及
局部代价地图里机器人附近（半径 0.6 m）的致命/内切栅格数；此外还记末端 tool0
在 map 下的位置——抓取失败时靠这一列判断"手臂到底有没有走到位姿命令那一点"，
把"执行错"和"感知给错"分开。卡死后直接看这一行就能知道是命令层、物理层还是
代价地图层出的问题。
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

WHEELS = ['front_left_wheel_joint', 'front_right_wheel_joint',
          'rear_left_wheel_joint', 'rear_right_wheel_joint']
WHEEL_LABELS = {'front_left_wheel_joint': 'FL', 'front_right_wheel_joint': 'FR',
                'rear_left_wheel_joint': 'RL', 'rear_right_wheel_joint': 'RR'}
# 夹爪两指：位置是"每指行程"，开口 = GRIPPER_OPEN_GAP - (左 + 右)。
# 载箱时开口约 0.3057（0.30 的箱宽被两指夹住；M8 实测 62 N），箱子掉了以后
# 指爪会一路收到 0.2280（空夹位），所以这一列能指出"箱子是哪一秒丢的"。
GRIPPER = ['gripper_left_joint', 'gripper_right_joint']
GRIPPER_OPEN_GAP = 0.34
BOX_PRESENT_GAP = 0.25
LETHAL = 99
INSCRIBED = 50
NEAR_RADIUS_M = 0.6


def yaw_degrees(quaternion):
    """Return the yaw of a quaternion in degrees (atan2 form, safe near ±90°)."""
    yaw = math.atan2(2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                     1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))
    return math.degrees(yaw)


class StallMonitor(Node):
    """Write one diagnostic line per second while the M8 task runs."""

    def __init__(self):
        super().__init__('stall_monitor')
        self.command = (0.0, 0.0, 0.0)
        self.odom = None
        self.amcl = None
        self.wheels = {}
        self.grippers = {}
        self.costmap = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Twist, '/cmd_vel', self._on_command, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self._on_costmap, 10)
        self.create_timer(1.0, self._tick)

    def _on_command(self, message):
        self.command = (message.linear.x, message.linear.y, message.angular.z)

    def _on_odom(self, message):
        position = message.pose.pose.position
        self.odom = (position.x, position.y, yaw_degrees(message.pose.pose.orientation))

    def _on_amcl(self, message):
        position = message.pose.pose.position
        self.amcl = (position.x, position.y)

    def _on_joints(self, message):
        for index, name in enumerate(message.name):
            if name in WHEELS:
                self.wheels[name] = message.velocity[index]
            elif name in GRIPPER:
                effort = message.effort[index] if index < len(message.effort) else 0.0
                self.grippers[name] = (message.position[index], effort)

    def _on_costmap(self, message):
        self.costmap = message

    def _nearby_cells(self):
        """Count lethal and inscribed cells within NEAR_RADIUS_M of the odom pose."""
        if self.costmap is None or self.odom is None:
            return -1, -1
        info = self.costmap.info
        if info.resolution <= 0.0:
            return -1, -1
        column = int((self.odom[0] - info.origin.position.x) / info.resolution)
        row = int((self.odom[1] - info.origin.position.y) / info.resolution)
        span = int(NEAR_RADIUS_M / info.resolution)
        lethal = inscribed = 0
        for drow in range(-span, span + 1):
            for dcolumn in range(-span, span + 1):
                current_row, current_column = row + drow, column + dcolumn
                if not 0 <= current_row < info.height or not 0 <= current_column < info.width:
                    continue
                value = self.costmap.data[current_row * info.width + current_column]
                if value >= LETHAL:
                    lethal += 1
                elif value >= INSCRIBED:
                    inscribed += 1
        return lethal, inscribed

    def _tooltip(self):
        """Return the tool0 tip position in map frame, or None if TF is not ready."""
        try:
            transform = self.tf_buffer.lookup_transform('map', 'tool0', rclpy.time.Time())
        except Exception:
            return None
        translation = transform.transform.translation
        return (translation.x, translation.y, translation.z)

    def _tick(self):
        """Print the current command, poses, wheel speeds and nearby costmap load."""
        lethal, inscribed = self._nearby_cells()
        if self.odom is None:
            odom_text = 'n/a'
        else:
            odom_text = '%.2f,%.2f,%.1f°' % self.odom
        if self.amcl is None:
            amcl_text = 'n/a'
        else:
            amcl_text = '%.2f,%.2f' % self.amcl
        wheels_text = ' '.join('%s=%+.1f' % (WHEEL_LABELS[name], self.wheels.get(name, 0.0))
                               for name in WHEELS)
        if len(self.grippers) == len(GRIPPER):
            left = self.grippers[GRIPPER[0]]
            right = self.grippers[GRIPPER[1]]
            gap = GRIPPER_OPEN_GAP - (left[0] + right[0])
            gripper_text = '夹爪 开口=%.4f %s 出力=%.1f/%.1f' % (
                gap, '载箱' if gap > BOX_PRESENT_GAP else '空夹', left[1], right[1])
        else:
            gripper_text = '夹爪 n/a'
        tooltip = self._tooltip()
        tool_text = 'n/a' if tooltip is None else '%.3f,%.3f,%.3f' % tooltip
        print('%s cmd=(%+.2f,%+.2f,%+.2f) odom=(%s) amcl=(%s) 工具=(%s) %s %s 近身0.6m 致命=%d 内切=%d'
              % (time.strftime('%H:%M:%S'), self.command[0], self.command[1], self.command[2],
                 odom_text, amcl_text, tool_text, wheels_text, gripper_text, lethal, inscribed),
              flush=True)


def main():
    """Run the monitor until the process is killed."""
    rclpy.init()
    node = StallMonitor()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
