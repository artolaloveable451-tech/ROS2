#!/usr/bin/env python3
"""Arm kinematics analysis: is the grasp pose inside the arm's real workspace?"""

# 为什么要有这个工具（M6 的教训）：
#   规划器给 "Invalid goal state"，IK 给 -31，"不可达"三个字既可能是**工作空间不够**
#   也可能是**某个关节转不到位**，而两者要改的东西完全不同（改站位 vs 改限位）。
#   本工具用纯数学复现这条臂的正运动学（已与仿真里的 /compute_fk 逐位对齐），
#   再用阻尼最小二乘求逆解，于是"到底是哪个关节卡住"可以**直接读出来**，
#   不必再起仿真、发服务、猜原因。秒级出结果。
#
# 关节链（与 warehouse_robot.urdf.xacro 严格一致）：
#   arm_base (−0.10, 0, 0.18) -> j1 绕z(前移0.02) -> j2 绕y(0.08) -> j3 绕y(0.20)
#   -> j4 绕z(0.18) -> j5 绕y(0.10) -> j6 绕z(0.07) -> tool0(0.05)

import numpy as np

ARM_BASE = np.array([-0.10, 0.0, 0.18])
OFFSETS = [0.02, 0.08, 0.20, 0.18, 0.10, 0.07]
AXES = ['z', 'y', 'y', 'z', 'y', 'z']
TOOL_OFFSET = 0.05
LIMITS = np.array([[-3.05, 3.05], [-1.75, 1.75], [-2.60, 2.60],
                   [-3.05, 3.05], [-2.00, 2.00], [-3.05, 3.05]])
LIMITS_WIDE_WRIST = LIMITS.copy()
LIMITS_WIDE_WRIST[4] = [-2.90, 2.90]


def rotation(axis: str, angle: float) -> np.ndarray:
    """Return the 3x3 rotation matrix about a principal axis."""
    c, s = np.cos(angle), np.sin(angle)
    if axis == 'x':
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 'y':
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def forward(q) -> tuple:
    """Return (position, rotation) of tool0 in base_link for joint values q."""
    position = ARM_BASE.copy()
    current = np.eye(3)
    for index, (offset, axis) in enumerate(zip(OFFSETS, AXES)):
        position = position + current @ np.array([0.0, 0.0, offset])
        current = current @ rotation(axis, q[index])
    position = position + current @ np.array([0.0, 0.0, TOOL_OFFSET])
    return position, current


def orientation_error(current: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Return the axis-angle vector rotating current onto target."""
    delta = target @ current.T
    cos_angle = max(-1.0, min(1.0, (np.trace(delta) - 1.0) / 2.0))
    angle = np.arccos(cos_angle)
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0],
                     delta[1, 0] - delta[0, 1]])
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        return np.zeros(3)
    return axis / norm * angle


def solve_ik(target_position, target_rotation, limits, restarts: int = 40) -> tuple:
    """Damped least squares IK; return (best_error_m, q, best_orientation_error)."""
    rng = np.random.default_rng(7)
    best = (1e9, None, 1e9)
    for _ in range(restarts):
        q = rng.uniform(limits[:, 0], limits[:, 1])
        for _ in range(200):
            position, current = forward(q)
            error = np.concatenate((target_position - position,
                                    orientation_error(current, target_rotation)))
            cost = np.linalg.norm(error)
            if cost < 1e-6:
                break
            jacobian = np.zeros((6, 6))
            for index in range(6):
                step = 1e-6
                bumped = q.copy()
                bumped[index] += step
                moved_position, moved_rotation = forward(bumped)
                jacobian[:3, index] = (moved_position - position) / step
                jacobian[3:, index] = orientation_error(current, moved_rotation) / step
            damping = 1e-3
            delta = np.linalg.solve(jacobian.T @ jacobian + damping * np.eye(6),
                                    jacobian.T @ error)
            q = np.clip(q + delta, limits[:, 0], limits[:, 1])
        position, current = forward(q)
        position_error = np.linalg.norm(target_position - position)
        angle_error = np.linalg.norm(orientation_error(current, target_rotation))
        if position_error < best[0]:
            best = (position_error, q.copy(), angle_error)
    return best


def rotation_from_axes(z_axis, x_hint) -> np.ndarray:
    """Build a rotation whose Z axis is z_axis and X axis is close to x_hint."""
    z = np.array(z_axis, dtype=float)
    z = z / np.linalg.norm(z)
    x = np.array(x_hint, dtype=float)
    x = x - z * float(x @ z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack((x, y, z))


def report(label: str, target_position, target_rotation, limits) -> None:
    """Solve and print one target with the given joint limits."""
    position_error, q, angle_error = solve_ik(target_position, target_rotation, limits)
    hit = [index + 1 for index in range(6)
           if abs(q[index] - limits[index][0]) < 1e-3
           or abs(q[index] - limits[index][1]) < 1e-3]
    print(f'  {label}: 位置误差={position_error * 1000:.1f} mm  姿态误差={angle_error:.4f} rad')
    print(f'    关节={np.round(q, 3).tolist()}  顶到限位的关节={hit or "无"}')


def main() -> int:
    """Entry point: answer whether the grasp pose is inside the arm's workspace."""
    target = np.array([0.342, 0.0, 0.300])
    grasp_rotation = rotation_from_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0))

    print('=== 目标：工具水平前伸 (Z=+x) 到 (0.342, 0, 0.300)，即当前抓取设计 ===')
    report('现行限位 j5=±2.00', target, grasp_rotation, LIMITS)
    report('放宽腕部 j5=±2.90', target, grasp_rotation, LIMITS_WIDE_WRIST)
    print('')

    print('=== 同一姿态下，沿 x 扫描可达性（现行限位 / 放宽腕部）===')
    for x in (0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60):
        point = np.array([x, 0.0, 0.300])
        tight, q_tight, a_tight = solve_ik(point, grasp_rotation, LIMITS, restarts=25)
        wide, _q_wide, _a_wide = solve_ik(point, grasp_rotation, LIMITS_WIDE_WRIST,
                                          restarts=25)
        print(f'  x={x:.2f}  现行 {tight * 1000:7.1f} mm (姿态 {a_tight:.3f})   '
              f'放宽 {wide * 1000:7.1f} mm')
    print('')

    print('=== 现行限位下，水平姿态在 z 方向的可达高度（x=0.342）===')
    for z in (0.30, 0.40, 0.50, 0.60):
        point = np.array([0.342, 0.0, z])
        error, _q, _a = solve_ik(point, grasp_rotation, LIMITS, restarts=25)
        print(f'  z={z:.2f} -> 位置误差 {error * 1000:7.1f} mm')
    print('')

    print('=== 与感知/抓取节点一致的实际位姿验证（X 轴 = 世界竖直向下）===')
    design = rotation_from_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0))
    # 站位 0.47 m：箱子近端面在 x=0.468，工具目标 = 0.468-0.058 = 0.410
    for label, x, z in (('工具目标 (抓取)', 0.410, 0.308),
                        ('预抓取  (-0.10)', 0.310, 0.308),
                        ('抬起: 纯上抬 +0.15', 0.410, 0.458),
                        ('抬起: 竖直 +0.08', 0.410, 0.388),
                        ('抬起: 后退0.10+升0.08', 0.310, 0.388),
                        ('抬起: 纯后退 0.10', 0.310, 0.308)):
        error, q, angle = solve_ik(np.array([x, 0.0, z]), design, LIMITS)
        ok = error < 0.002 and angle < 0.01
        print(f'  {"OK  " if ok else "FAIL"} {label:22s} 位置误差 {error * 1000:7.2f} mm  '
              f'姿态误差 {angle:.4f}')
        if ok:
            print(f'        解: {np.round(q, 3).tolist()}')
    print('')

    print('=== 对照：同一位置的其它姿态（说明为什么必须转 180 度）===')
    for label, x_hint in (('X=上 (原设计)', (0.0, 0.0, 1.0)),
                          ('X=下 (现设计)', (0.0, 0.0, -1.0))):
        rotation_target = rotation_from_axes((1.0, 0.0, 0.0), x_hint)
        error, q, angle = solve_ik(target, rotation_target, LIMITS, restarts=40)
        hit = [index + 1 for index in range(6)
               if abs(q[index] - LIMITS[index][0]) < 1e-3
               or abs(q[index] - LIMITS[index][1]) < 1e-3]
        print(f'  {label:14s} 位置误差 {error * 1000:6.2f} mm  姿态误差 {angle:.4f} rad  '
              f'顶限位关节={hit or "无"}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
