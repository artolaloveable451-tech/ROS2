"""Depth lookup and 3D back-projection (pure functions)."""

# 职责：把"图像上的一个像素 + 该处深度"变成"相机光学系下的 3D 点"，
# 再用给定的旋转/平移把它搬到 base_link。TF 查询留在节点里，这里只做数学，
# 因此可以脱离 ROS 与仿真直接单测。

import math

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


def masked_median_depth(depth_image: np.ndarray, mask: np.ndarray,
                        u: float, v: float, patch: int = 7,
                        scale: float = 0.001,
                        min_mask_ratio: float = 0.75) -> float | None:
    """
    Robust interior depth: 7x7 mask-gated median with boundary rejection.

    论文实验结论：面内 7x7 中值可将中位误差由 4.7 mm 降至 0.9 mm（p95 13.7 -> 2.6 mm），
    而边界外像素在任何滤波下都会出现米级深度翻面，因此必须做边缘拒判而非盲目滤波。
    """
    if depth_image is None or depth_image.size == 0 or mask is None or mask.size == 0:
        return None
    if depth_image.shape[:2] != mask.shape[:2]:
        return None

    height, width = depth_image.shape[:2]
    half = patch // 2
    u_int = int(round(u))
    v_int = int(round(v))
    u_min = u_int - half
    u_max = u_int + half + 1
    v_min = v_int - half
    v_max = v_int + half + 1
    if u_min < 0 or u_max > width or v_min < 0 or v_max > height:
        return None

    mask_window = mask[v_min:v_max, u_min:u_max] > 0
    if float(np.mean(mask_window)) < min_mask_ratio:
        return None

    depth_window = depth_image[v_min:v_max, u_min:u_max].astype(np.float64) * scale
    valid = depth_window[mask_window & (depth_window > 0.0) & np.isfinite(depth_window)]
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


def rotation_to_quaternion(rotation: np.ndarray) -> tuple:
    """Convert a 3x3 rotation matrix into a (x, y, z, w) quaternion."""
    # 用分支法而不是"trace 公式一把梭"：trace 接近 0 时 (w = sqrt(trace+1)/2) 会因
    # 除小数放大误差，选最大分量所在分支数值最稳。
    m = np.asarray(rotation, dtype=np.float64)
    trace = float(m[0, 0] + m[1, 1] + m[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return 0.0, 0.0, 0.0, 1.0
    return x / norm, y / norm, z / norm, w / norm


def grasp_orientation(point_base: np.ndarray) -> tuple:
    """
    Return the (x, y, z, w) grasp orientation for a target point in base_link.

    本函数修的是 M6 两个**几何性错误**，两个都靠"规划器说不可达"永远查不出来：
    1. 旧实现只给"绕 Z 轴的 yaw"，而绕 Z 旋转不改变 Z 轴本身 —— 等于要求末端工具
       Z 轴竖直朝上（口朝天）去够前方的箱子，六轴臂基本无解。
    2. 修正 Z 轴后仍不可达：`X 轴朝上`需要末端滚转整整 180°，而 arm_joint_6 的限位是
       ±3.05 rad（±174.7°），**差 5.3° 转不过去**（实测姿态残差恰好 0.0894 rad）。
       平行夹爪上下对称，绕接近轴转 180° 物理上完全等价，且该姿态有精确解
       （[0, 0.472, 1.699, 0, -0.6, 0]，位置误差 0.0 mm、姿态误差 0.0000）。
       所以 X 轴取**世界竖直向下**。

    正确做法是按工具坐标系定义构造姿态：
      Z 轴 = 车体正前方（手指沿 +Z 伸出，所以 Z 就是伸入方向）；
      X 轴 = 世界竖直向下（掌板是 X-Y 平面上的板，X 竖直则掌板成一面竖墙正对箱子）；
      Y 轴 = Z x X，即两指张开的方向，水平且与接近方向垂直。

    2026-10-14（M8 第五轮 20261014-233228 实证）**再加一条：Z 轴取车体正前方，不取"指向目标点"**。
      旧实现 approach = normalize((x, y, 0)) 让工具指向箱子，于是"箱子偏在心轴外 0.053 m"就把
      指爪平面相对箱侧面拧了 atan(0.053/0.47)=6.4°；斜着合拢时两指先碰箱子的**棱**而不是面，
      夹持力只有 0.039（阈值 0.05）判为"只贴住未夹紧"，还把箱子推走 82 mm。
      抓取点的**位置**由机械臂 IK 平移补上（感知给的就是 base_link 下的三维点），姿态不该跟着斜：
      车体已被 ALIGNING 摆正到与货架平行（残差 ≤2.9°），所以"车体正前方"就是"正对箱面"。
      改后斜角只剩摆正残差，0.30×0.20 的对角投影 0.310 m，对 0.38 m 全开开口余量 35 mm/边，
      且两指面正对箱侧面接触（20261014-233228 那轮的 6.4° 斜置还额外逼着开口要 0.320 m）。
    """
    del point_base  # 姿态与目标点无关（位置由 IK 负责）；形参保留是为了不动调用方
    approach = np.array([1.0, 0.0, 0.0], dtype=np.float64)

    x_axis = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    y_axis = np.cross(approach, x_axis)
    y_norm = float(np.linalg.norm(y_axis))
    if y_norm < 1e-9:
        return 0.0, 0.0, 0.0, 1.0
    y_axis = y_axis / y_norm

    rotation = np.column_stack((x_axis, y_axis, approach))
    return rotation_to_quaternion(rotation)
