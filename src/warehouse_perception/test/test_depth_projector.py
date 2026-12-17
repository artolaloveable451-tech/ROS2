"""Depth and 3D projection tests: the part that must be right for grasping."""

import numpy as np
import pytest

from warehouse_perception.depth_projector import (
    apply_transform,
    back_project,
    effective_depth_scale,
    grasp_orientation,
    masked_median_depth,
    median_depth,
    quaternion_to_rotation,
)


def test_median_depth_ignores_zeros_and_returns_metres():
    depth = np.array([[0, 0, 0], [0, 1500, 0], [0, 0, 0]], dtype=np.uint16)
    assert median_depth(depth, u=1, v=1, patch=3, scale=0.001) == pytest.approx(1.5)


def test_median_depth_is_robust_to_a_single_outlier():
    depth = np.full((5, 5), 1000, dtype=np.uint16)
    depth[2, 2] = 60000                     # 单个飞点
    assert median_depth(depth, u=2, v=2, patch=5, scale=0.001) == pytest.approx(1.0)


def test_median_depth_returns_none_for_all_invalid():
    depth = np.zeros((5, 5), dtype=np.uint16)
    assert median_depth(depth, u=2, v=2, patch=3) is None


def test_median_depth_returns_none_for_empty_image():
    assert median_depth(np.zeros((0, 0), dtype=np.uint16), u=0, v=0) is None


def test_median_depth_handles_pixel_at_the_border():
    depth = np.full((4, 4), 2000, dtype=np.uint16)
    assert median_depth(depth, u=0, v=0, patch=5, scale=0.001) == pytest.approx(2.0)


def test_back_project_centre_pixel_is_on_the_optical_axis():
    point = back_project(320.0, 240.0, 2.0, fx=600.0, fy=600.0, cx=320.0, cy=240.0)
    assert point == pytest.approx(np.array([0.0, 0.0, 2.0]))


def test_back_project_offsets_follow_pinhole_geometry():
    point = back_project(420.0, 240.0, 3.0, fx=600.0, fy=600.0, cx=320.0, cy=240.0)
    # u - cx = 100 px，深度 3 m，fx 600 -> x = 0.5 m
    assert point[0] == pytest.approx(0.5)
    assert point[1] == pytest.approx(0.0)
    assert point[2] == pytest.approx(3.0)


def test_quaternion_identity_is_identity_matrix():
    assert quaternion_to_rotation(0.0, 0.0, 0.0, 1.0) == pytest.approx(np.eye(3))


def test_quaternion_yaw_90_degrees_rotates_x_to_y():
    rotation = quaternion_to_rotation(0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4))
    rotated = rotation @ np.array([1.0, 0.0, 0.0])
    assert rotated == pytest.approx(np.array([0.0, 1.0, 0.0]), abs=1e-9)


def test_quaternion_zero_norm_falls_back_to_identity():
    assert quaternion_to_rotation(0.0, 0.0, 0.0, 0.0) == pytest.approx(np.eye(3))


def test_apply_transform_translation_only():
    point = apply_transform(np.array([1.0, 2.0, 3.0]), np.eye(3),
                            np.array([0.2, 0.0, 0.3]))
    assert point == pytest.approx(np.array([1.2, 2.0, 3.3]))


def test_apply_transform_rotation_then_translation():
    rotation = quaternion_to_rotation(0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4))
    point = apply_transform(np.array([1.0, 0.0, 0.0]), rotation,
                            np.array([0.0, 0.0, 0.1]))
    assert point == pytest.approx(np.array([0.0, 1.0, 0.1]), abs=1e-9)


def test_grasp_orientation_keeps_tool_z_on_the_vehicle_forward_axis():
    """
    Tool Z stays on the vehicle's +X even when the target sits off-axis.

    2026-10-14（M8 20261014-233228）改的语义：姿态不再"指向目标点"。指向目标点会让指爪平面
    跟着箱子偏航一起拧（偏 0.053 m 就是 6.4°），斜着合拢时两指先碰箱子的棱，夹持力掉到 0.039
    且把箱子推走 82 mm。目标点的横向偏移由机械臂 IK 平移补，姿态保持与车体对齐即可。
    """
    rotation = quaternion_to_rotation(*grasp_orientation(np.array([2.0, 0.8, 0.5])))
    assert rotation[:, 2] == pytest.approx(np.array([1.0, 0.0, 0.0]), abs=1e-9)


def test_grasp_orientation_keeps_palm_vertical_and_fingers_horizontal():
    """
    X axis points down: pointing up needs 180 deg, which exceeds arm_joint_6.

    两指张开方向（Y 轴）必须落在车体横向（+Y），这样指面正对箱子的 0.30 m 侧面。
    """
    rotation = quaternion_to_rotation(*grasp_orientation(np.array([1.5, 1.5, 0.3])))
    assert rotation[:, 1] == pytest.approx(np.array([0.0, 1.0, 0.0]), abs=1e-9)
    assert rotation[:, 0] == pytest.approx(np.array([0.0, 0.0, -1.0]), abs=1e-9)
    assert rotation[2, 1] == pytest.approx(0.0, abs=1e-9)


def test_grasp_orientation_ignores_the_target_direction():
    """Target straight ahead and target far to the side give the same orientation."""
    straight = grasp_orientation(np.array([0.5, 0.0, 0.3]))
    sideways = grasp_orientation(np.array([0.5, 0.4, 0.3]))
    assert straight == pytest.approx(sideways)


def test_depth_scale_depends_on_encoding():
    """32FC1 is already in metres; 16UC1 needs the millimetre factor."""
    assert effective_depth_scale('32FC1', 0.001) == pytest.approx(1.0)
    assert effective_depth_scale('16UC1', 0.001) == pytest.approx(0.001)
    assert effective_depth_scale('mono16', 0.001) == pytest.approx(0.001)


def test_masked_median_depth_uses_only_mask_interior():
    """In-plane 7x7 masked median ignores background pixels outside the mask."""
    depth = np.full((20, 20), 3.5, dtype=np.float32)
    mask = np.zeros((20, 20), dtype=np.uint8)
    mask[4:16, 4:16] = 255
    depth[4:16, 4:16] = 0.47
    depth[10, 10] = 2.80   # 单个面内噪声点应被 7x7 中值滤除
    result = masked_median_depth(depth, mask, u=10.0, v=10.0, patch=7, scale=1.0)
    assert result == pytest.approx(0.47)


def test_masked_median_depth_rejects_boundary_and_image_border():
    """Boundary patches with low mask coverage or border clipping are rejected."""
    depth = np.full((20, 20), 0.5, dtype=np.float32)
    mask = np.zeros((20, 20), dtype=np.uint8)
    mask[5:15, 5:15] = 255
    # 采样点落在边界上：7x7 窗口超过一半在掩膜外，应直接拒判
    assert masked_median_depth(depth, mask, u=5.0, v=5.0, patch=7, scale=1.0) is None
    # 采样点贴近图像边缘：7x7 窗口越界，应拒判
    full_mask = np.full((20, 20), 255, dtype=np.uint8)
    assert masked_median_depth(depth, full_mask, u=1.0, v=1.0, patch=7, scale=1.0) is None
