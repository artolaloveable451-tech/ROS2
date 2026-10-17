#!/usr/bin/env python3
"""Probe how far forward the arm can place a tote onto the packing table."""

# 为什么要单独探一次（M8 的教训）：
#   放置参数 place_forward_ 我先按"台子在前方 0.60 m"写死，结果 PLACE_TRANSIT
#   规划失败（MoveIt 给不出解）—— 不是规划器笨，是 0.60 m 已经超出这条臂在
#   水平前伸姿态下的工作空间（实测位置误差 105.6 mm）。取货姿态能到 0.41 m
#   是因为货架近；放台面时机器人被 nav2 的 robot_radius 挡在台面近边前 0.40 m，
#   箱子沿进给方向还有 0.10 m 半深 —— 落点所需前伸恒为 0.50 m。
#   这条硬约束必须在改参数之前用纯数学确认，别再靠"改完跑一遍仿真"试错。
#
# 姿态与取货/载箱一致：工具 Z 轴水平前伸(+x)、工具 X 轴朝下（见 arm_workspace.py）。
# 高度换算：base_link 在世界上 0.075 m、箱子高 0.15 m，故
#   台面顶面的世界高度数值 == 落点所需的 base_link z 数值（0.35 世界 -> z=0.35）。
#
# 用法: python3 tools/place_reach_probe.py

import numpy as np

from arm_workspace import LIMITS, rotation_from_axes, solve_ik

# 载箱/放置姿态：工具 Z 轴 (=进给方向) 水平前伸，工具 X 轴 (=箱体竖直边) 朝下
CARRY_ROTATION = rotation_from_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0))
XS = [0.46, 0.48, 0.50, 0.52, 0.54]
ZS = [0.25, 0.27, 0.29, 0.31, 0.33, 0.35, 0.40]
GOOD_MM = 5.0
RESTARTS = 20     # 40 次重启更稳但慢一倍；20 次对这条 6 轴冗余臂已足够
ROBOT_RADIUS = 0.40
TOTE_HALF_DEPTH = 0.10


def main() -> int:
    """Print the reachability grid, then the parameter recommendation."""
    print('放置姿态前伸可达性（位置误差 mm，< 5 mm 视为可达）')
    print('z\\x  ' + ''.join(f'{x:7.2f}' for x in XS) + '    最大可达 x')
    for z in ZS:
        errors = [solve_ik(np.array([x, 0.0, z]), CARRY_ROTATION, LIMITS, RESTARTS)[0] * 1000.0
                  for x in XS]
        reachable = [x for x, error in zip(XS, errors) if error < GOOD_MM]
        row = ''.join(f'{error:7.1f}' for error in errors)
        print(f'{z:4.2f} {row}    {max(reachable, default=0.0):.2f} m')
    need = ROBOT_RADIUS + TOTE_HALF_DEPTH
    print('')
    print(f'落点所需前伸 = robot_radius {ROBOT_RADIUS:.2f} + 箱半深 {TOTE_HALF_DEPTH:.2f}'
          f' = {need:.2f} m（硬约束：机器人停在台面近边前 0.40 m，箱子还有 0.10 m 半深）')
    print('转场高度 = 落点高度 + place_transit_lift_，z 越高可达 x 越小，'
          '故转场应在落点之后原地抬升而不是边抬边前进。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
