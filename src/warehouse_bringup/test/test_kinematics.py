"""Mecanum kinematics tests: IK/FK consistency and odometry integration."""

import math

import pytest

from warehouse_bringup.kinematics import (
    MecanumGeometry,
    integrate_pose,
    twist_to_wheel_speeds,
    wheel_speeds_to_twist,
    yaw_to_quaternion,
)

GEOMETRY = MecanumGeometry(wheel_radius=0.075, half_base_x=0.175, half_base_y=0.160)


@pytest.mark.parametrize('twist', [
    (0.5, 0.0, 0.0),      # 纯前进
    (0.0, 0.3, 0.0),      # 纯横移（麦轮的关键能力）
    (0.0, 0.0, 0.4),      # 原地旋转
    (0.5, 0.2, -0.3),     # 组合运动
    (-0.4, -0.15, 0.25),  # 反向组合
])
def test_inverse_then_forward_kinematics_round_trip(twist):
    """Inverse then forward kinematics must return the original twist."""
    wheel_speeds = twist_to_wheel_speeds(*twist, geometry=GEOMETRY)
    recovered = wheel_speeds_to_twist(*wheel_speeds, geometry=GEOMETRY)
    assert recovered == pytest.approx(twist, abs=1e-9)


def test_pure_forward_drives_all_wheels_forward():
    speeds = twist_to_wheel_speeds(0.5, 0.0, 0.0, GEOMETRY)
    assert all(speed > 0.0 for speed in speeds)


def test_pure_strafe_makes_left_and_right_opposite():
    front_left, front_right, rear_left, rear_right = twist_to_wheel_speeds(0.0, 0.3, 0.0, GEOMETRY)
    assert front_left < 0.0 < front_right
    assert rear_left > 0.0 > rear_right


def test_pure_rotation_is_symmetric():
    front_left, front_right, rear_left, rear_right = twist_to_wheel_speeds(0.0, 0.0, 0.4, GEOMETRY)
    assert front_left == pytest.approx(-front_right)
    assert rear_left == pytest.approx(-rear_right)


def test_zero_twist_stops_the_wheels():
    assert twist_to_wheel_speeds(0.0, 0.0, 0.0, GEOMETRY) == (0.0, 0.0, 0.0, 0.0)


def test_wheel_speeds_are_clamped_to_the_limit():
    speeds = twist_to_wheel_speeds(50.0, 0.0, 0.0, GEOMETRY)
    assert all(abs(speed) <= GEOMETRY.max_wheel_speed for speed in speeds)


def test_integrate_forward_motion_along_x():
    x, y, yaw = integrate_pose(0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 2.0)
    assert (x, y, yaw) == pytest.approx((1.0, 0.0, 0.0))


def test_integrate_strafe_motion_along_y():
    x, y, yaw = integrate_pose(0.0, 0.0, 0.0, 0.0, 0.4, 0.0, 1.0)
    assert (x, y, yaw) == pytest.approx((0.0, 0.4, 0.0))


def test_integrate_motion_in_rotated_frame():
    # 朝 +y（yaw=pi/2）前进 1 m，世界系里应落在 +y
    x, y, _ = integrate_pose(0.0, 0.0, math.pi / 2, 1.0, 0.0, 0.0, 1.0)
    assert x == pytest.approx(0.0, abs=1e-9)
    assert y == pytest.approx(1.0)


def test_integrate_rotation_wraps_yaw():
    _, _, yaw = integrate_pose(0.0, 0.0, 0.0, 0.0, 0.0, math.pi, 1.0)
    assert abs(yaw) <= math.pi + 1e-9


def test_integrate_ignores_non_positive_dt():
    assert integrate_pose(1.0, 2.0, 0.3, 0.5, 0.0, 0.1, 0.0) == (1.0, 2.0, 0.3)
    assert integrate_pose(1.0, 2.0, 0.3, 0.5, 0.0, 0.1, -1.0) == (1.0, 2.0, 0.3)


def test_yaw_to_quaternion_is_normalized():
    for yaw in (0.0, 0.7, -2.1, 3.0):
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        assert qx == pytest.approx(0.0)
        assert qy == pytest.approx(0.0)
        assert math.sqrt(qz * qz + qw * qw) == pytest.approx(1.0)


def test_lever_is_sum_of_half_bases():
    assert GEOMETRY.lever == pytest.approx(GEOMETRY.half_base_x + GEOMETRY.half_base_y)
