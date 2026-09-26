"""Mecanum wheel kinematics and odometry: pure math, no ROS dependency."""

# 为什么把运动学单独拆出来：它是最容易出错、也最值得测的一块。
# 放在这里可以脱离 ROS 与仿真直接跑单元测试（IK -> FK 必须回到原值）。

import math
from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class MecanumGeometry:
    """Wheel radius and the two lever arms of the IK matrix."""

    # 必须与 urdf 的 wheel_base_x / wheel_base_y 一致（单一真源约束，见 architecture.md §7）。
    # 半轮距 > 半轴距：DART 只有各向同性摩擦，否则原地转向被侧向擦地力矩卡死。
    wheel_radius: float = 0.075
    half_base_x: float = 0.15
    half_base_y: float = 0.20
    max_wheel_speed: float = 30.0

    @property
    def lever(self) -> float:
        """Sum of the lever arms; the yaw coefficient of the IK matrix."""
        return self.half_base_x + self.half_base_y


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def twist_to_wheel_speeds(vx: float, vy: float, wz: float,
                          geometry: MecanumGeometry) -> Tuple[float, float, float, float]:
    """Convert a body twist into (front_left, front_right, rear_left, rear_right)."""
    lever = geometry.lever
    radius = geometry.wheel_radius
    limit = geometry.max_wheel_speed
    front_left = (vx - vy - lever * wz) / radius
    front_right = (vx + vy + lever * wz) / radius
    rear_left = (vx + vy - lever * wz) / radius
    rear_right = (vx - vy + lever * wz) / radius
    return (
        _clamp(front_left, limit),
        _clamp(front_right, limit),
        _clamp(rear_left, limit),
        _clamp(rear_right, limit),
    )


def wheel_speeds_to_twist(front_left: float, front_right: float,
                          rear_left: float, rear_right: float,
                          geometry: MecanumGeometry) -> Tuple[float, float, float]:
    """Forward kinematics: wheel angular velocities back into a body twist."""
    radius = geometry.wheel_radius
    lever = geometry.lever
    vx = radius / 4.0 * (front_left + front_right + rear_left + rear_right)
    vy = radius / 4.0 * (-front_left + front_right + rear_left - rear_right)
    wz = radius / (4.0 * lever) * (-front_left + front_right - rear_left + rear_right)
    return vx, vy, wz


def integrate_pose(x: float, y: float, yaw: float,
                   vx: float, vy: float, wz: float, dt: float) -> Tuple[float, float, float]:
    """Integrate one step of body-frame twist into the world pose (2D)."""
    if dt <= 0.0:
        return x, y, yaw
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    # 车体速度先旋到世界系，再推进一步：麦轮有侧向速度 vy，不能像差速车那样忽略它
    new_x = x + (vx * cos_yaw - vy * sin_yaw) * dt
    new_y = y + (vx * sin_yaw + vy * cos_yaw) * dt
    new_yaw = math.atan2(math.sin(yaw + wz * dt), math.cos(yaw + wz * dt))
    return new_x, new_y, new_yaw


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Convert a planar yaw into a (x, y, z, w) quaternion."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)
