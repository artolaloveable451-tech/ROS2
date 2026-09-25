"""Depth lookup and 3D back-projection (pure functions)."""

# 职责：把"图像上的一个像素 + 该处深度"变成"相机光学系下的 3D 点"，
# 再用给定的旋转/平移把它搬到 base_link。TF 查询留在节点里，这里只做数学，
# 因此可以脱离 ROS 与仿真直接单测。

import numpy as np


def median_depth(depth_image: np.ndarray, u: float, v: float, patch: int = 5,
                 scale: float = 0.001) -> float | None:
    """Robust depth at a pixel: median over a patch, ignoring zeros/NaN."""
    # scale 把原始深度值换算成米（仿真与 RealSense 都是毫米 -> 0.001）。
    # 单点取值极易被空洞或噪声毁掉，所以取 patch 中位数并剔除无效值。
    if depth_image is None or depth_image.size == 0:
        return None

    height, width = depth_image.shape[:2]
    half = patch // 2
    u_min = max(0, int(u) - half)
    u_max = min(width, int(u) + half + 1)
    v_min = max(0, int(v) - half)
    v_max = min(height, int(v) + half + 1)
    if u_min >= u_max or v_min >= v_max:
        return None

    window = depth_image[v_min:v_max, u_min:u_max].astype(np.float64) * scale
    valid = window[(window > 0.0) & np.isfinite(window)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def effective_depth_scale(encoding: str, configured_scale: float) -> float:
    """Return the raw-to-metre scale for a depth image encoding."""
    # Gazebo 的 rgbd_camera 发布 32FC1（单位就是米），RealSense/多数真机是 16UC1（毫米）。
    # 对 32FC1 再乘 0.001 会把 2 m 变成 2 mm——位姿会退化成相机自身位置，而且完全不报错。
    if encoding in ("32FC1", "64FC1"):
        return 1.0
    return configured_scale


def back_project(u: float, v: float, depth_m: float,
                 fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    """Project a pixel plus depth into the camera optical frame (x right, y down, z forward)."""
    return np.array([
        (u - cx) * depth_m / fx,
        (v - cy) * depth_m / fy,
        depth_m,
    ], dtype=np.float64)


def apply_transform(point: np.ndarray, rotation: np.ndarray,
                    translation: np.ndarray) -> np.ndarray:
    """Apply a rigid transform (R, t) to a 3D point: p_base = R @ p + t."""
    return rotation @ point + translation


def quaternion_to_rotation(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Convert a quaternion into a 3x3 rotation matrix."""
    norm = float(np.sqrt(x * x + y * y + z * z + w * w))
    if norm < 1e-9:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def yaw_towards_camera(point_base: np.ndarray) -> float:
    """Return a planar yaw the gripper should use to face the object from base_link."""
    return float(np.arctan2(point_base[1], point_base[0]))
