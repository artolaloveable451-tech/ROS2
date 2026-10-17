"""
抓取几何探针：任务还在跑的时候，把"差多少"量出来（全部只读，不发命令）。

为什么要它：M8 抓取阶段连续多轮出现"合爪停在 0.2840、出力 0.00"，这个组合说明
指爪合拢时箱子不在两指之间；但单看日志无法区分是**执行没到位**（手臂没走到命令
的位姿）还是**感知给错**（目标点本身就偏了）。本探针每秒记录：

- `map <- base_footprint`：机器人实际位置与朝向；
- `map <- tool0`：末端实际位置；
- `/perception/detections` 里最近的箱子点——它声明在 base_link 下，探针按当前
  `map <- base_footprint` 换算到 map，直接和 tool0 比较；
- 夹爪开口与出力。

于是"箱子在 base 前方 0.471 m"这种命令值可以和"末端实际在箱子点上 0.05 m 以内"
这类实测值对齐，从而把误差分摊到底盘、手臂、感知三者身上。
"""

import math

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

GRIPPER = ('gripper_left_joint', 'gripper_right_joint')
OPEN_GAP = 0.34


def yaw_of(quaternion):
    """Return the yaw of a quaternion in radians (atan2 form, safe near ±90°)."""
    return math.atan2(2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))


class GraspPoseProbe(Node):
    """Print base pose, tool pose, perceived box point and gripper per second."""

    def __init__(self):
        super().__init__('grasp_pose_probe')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.detections = None
        self.gripper = None
        self.create_subscription(PoseArray, '/perception/detections', self._on_detections, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_timer(1.0, self._tick)

    def _on_detections(self, message):
        if message.poses:
            self.detections = message

    def _on_joints(self, message):
        """Record the gripper opening (0.34 minus both finger travels) and effort."""
        fingers = {}
        for index, name in enumerate(message.name):
            if name in GRIPPER:
                effort = message.effort[index] if index < len(message.effort) else 0.0
                fingers[name] = (message.position[index], effort)
        if len(fingers) == 2:
            gap = OPEN_GAP - sum(value[0] for value in fingers.values())
            self.gripper = (gap, sum(value[1] for value in fingers.values()))

    def _lookup(self, frame):
        """Return (x, y, z, yaw) of frame in map, or None while TF is not ready."""
        try:
            transform = self.tf_buffer.lookup_transform('map', frame, Time())
        except Exception:
            return None
        translation = transform.transform.translation
        return (translation.x, translation.y, translation.z, yaw_of(transform.transform.rotation))

    def _nearest_box_in_map(self, base):
        """Return the nearest detected point in map frame, converted from base_link."""
        if self.detections is None or base is None:
            return None
        best = None
        for pose in self.detections.poses:
            position = pose.position
            if position.x <= 0.0:
                continue
            cosine, sine = math.cos(base[3]), math.sin(base[3])
            mapped = (base[0] + cosine * position.x - sine * position.y,
                      base[1] + sine * position.x + cosine * position.y,
                      base[2] + position.z)
            if best is None or mapped[0] ** 2 + mapped[1] ** 2 < best[0] ** 2 + best[1] ** 2:
                best = mapped
        return best

    def _tick(self):
        """Print one diagnostic line per second."""
        base = self._lookup('base_footprint')
        tool = self._lookup('tool0')
        if base is None or tool is None:
            print('等待 TF…', flush=True)
            return
        box = self._nearest_box_in_map(base)
        if box is None:
            box_text = '箱=(n/a) 距末端=n/a'
        else:
            distance = math.sqrt((box[0] - tool[0]) ** 2 + (box[1] - tool[1]) ** 2
                                 + (box[2] - tool[2]) ** 2)
            box_text = '箱=(%.3f,%.3f,%.3f) 距末端=%.3f' % (box[0], box[1], box[2], distance)
        if self.gripper is None:
            gripper_text = '夹爪 n/a'
        else:
            gripper_text = '夹爪 开口=%.4f 出力=%.1f' % self.gripper
        print('base=(%.3f,%.3f,%.1f°) 工具=(%.3f,%.3f,%.3f) %s %s'
              % (base[0], base[1], math.degrees(base[3]), tool[0], tool[1], tool[2],
                 box_text, gripper_text), flush=True)


def main():
    """Run the probe until the process is killed."""
    rclpy.init()
    node = GraspPoseProbe()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
