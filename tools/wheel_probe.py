"""
轮级麦轮探针：下发的命令数组 vs 关节反馈轮速 vs Gazebo 真值。

为什么需要它：只看最终位姿的探针无法区分"命令根本没送到"和"命令送到了、但车体不转"。
本探针用 rclpy 直接发 /cmd_vel（不走 ros2 CLI，避免启动延迟污染计时），同时抓
/wheel_velocity_controller/commands（下发目标）与 /joint_states（轮子实际转速），
因此可以把故障定位到命令链路或物理接触。
"""

import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

WHEELS = ['front_left_wheel_joint', 'front_right_wheel_joint',
          'rear_left_wheel_joint', 'rear_right_wheel_joint']
TRUTH_AWK = ('/name: "warehouse_robot"/{f=1} f && /x:|y:|z:|w:/{v[n++]=$2} '
             'f && n>=7{printf "x=%.3f y=%.3f yaw=%.1f", v[0], v[1], '
             '2*atan2(v[5], v[6])*57.29578; exit}')
HOLD_S = 3.0
SAMPLE_S = 0.05
ZERO_S = 0.6
SETTLE_S = 1.2


def gazebo_truth():
    """Return the robot pose as reported by Gazebo itself (独立真值)."""
    cmd = "timeout 12 ign topic -e -t /world/warehouse/pose/info -n 1 | awk '%s'" % TRUTH_AWK
    try:
        done = subprocess.run(['bash', '-lc', cmd], capture_output=True, text=True, timeout=45)
    except subprocess.TimeoutExpired:
        return 'timeout'
    return done.stdout.strip() or 'n/a'


def mean(values):
    """Return the arithmetic mean, or NaN when there is no sample."""
    return sum(values) / len(values) if values else float('nan')


class WheelProbe(Node):
    """Collect commands, wheel feedback and odometry while driving the base."""

    def __init__(self):
        super().__init__('wheel_probe')
        self.command = None
        self.joints = {}
        self.odom = None
        self.create_subscription(Float64MultiArray, '/wheel_velocity_controller/commands',
                                 self._on_command, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

    def _on_command(self, message):
        self.command = list(message.data)

    def _on_joints(self, message):
        for index, name in enumerate(message.name):
            if name in WHEELS:
                self.joints[name] = message.velocity[index]

    def _on_odom(self, message):
        quaternion = message.pose.pose.orientation
        position = message.pose.pose.position
        # 必须用 atan2：先前写成分子/分母的裸比值，yaw 接近 ±90° 时分母趋零，
        # 读数会炸成 -1542° 这种假值，把真实旋转掩盖掉。
        yaw = math.atan2(2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                         1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))
        self.odom = (position.x, position.y, math.degrees(yaw))

    def drive(self, vx, vy, wz, seconds):
        """Publish one twist for `seconds` and sample the command and the wheel feedback."""
        commands, feedback = [], {name: [] for name in WHEELS}
        end = time.time() + seconds
        while time.time() < end:
            self.publisher.publish(Twist(linear=Vector3(x=vx, y=vy), angular=Vector3(z=wz)))
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.command:
                commands.append(self.command)
            for name in WHEELS:
                if name in self.joints:
                    feedback[name].append(self.joints[name])
            time.sleep(SAMPLE_S)
        return commands, feedback

    def stop(self):
        """Publish a zero twist briefly so the base really halts."""
        end = time.time() + ZERO_S
        while time.time() < end:
            self.publisher.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(SAMPLE_S)


def main():
    """Run the four mecanum cases and print command, feedback and truth for each."""
    rclpy.init()
    probe = WheelProbe()
    deadline = time.time() + 20.0
    while probe.odom is None and time.time() < deadline:
        rclpy.spin_once(probe, timeout_sec=0.2)
    if probe.odom is None:
        print('FAIL  /odom 没有数据，无法开始')
        return
    cases = [('R+ 纯旋转', 0.0, 0.0, 0.5), ('R- 反向纯旋转', 0.0, 0.0, -0.5),
             ('F+ 纯前进', 0.2, 0.0, 0.0), ('L+ 纯侧移', 0.0, 0.2, 0.0)]
    for label, vx, vy, wz in cases:
        print('\n=== %s：linear=(%.2f, %.2f) angular=%.2f ===' % (label, vx, vy, wz), flush=True)
        before = probe.odom
        print('  Gazebo 真值(前) %s' % gazebo_truth(), flush=True)
        print('  odom(前) x=%.3f y=%.3f yaw=%.1f°' % before, flush=True)
        commands, feedback = probe.drive(vx, vy, wz, HOLD_S)
        probe.stop()
        time.sleep(SETTLE_S)
        if commands:
            means = [mean([sample[i] for sample in commands]) for i in range(4)]
            print('  下发命令均值 FL=%+.3f FR=%+.3f RL=%+.3f RR=%+.3f rad/s (n=%d)'
                  % (means[0], means[1], means[2], means[3], len(commands)), flush=True)
        else:
            print('  下发命令均值：没抓到 /wheel_velocity_controller/commands', flush=True)
        for name in WHEELS:
            print('  轮速反馈 %-24s 均值=%+.3f rad/s (n=%d)'
                  % (name, mean(feedback[name]), len(feedback[name])), flush=True)
        after = probe.odom
        print('  Gazebo 真值(后) %s' % gazebo_truth(), flush=True)
        print('  odom(后) x=%.3f y=%.3f yaw=%.1f°  Δyaw_odom=%+.1f°'
              % (after[0], after[1], after[2], after[2] - before[2]), flush=True)
    probe.destroy_node()
    rclpy.shutdown()


main()
