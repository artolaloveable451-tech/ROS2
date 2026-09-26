# nav2_params.yaml 的来源与改动（务必保持同步）

本文件**不是手写的**，它由官方的 `nav2_bringup/params/nav2_params.yaml` 派生，
再用脚本做定点改动。手写一份完整 Nav2 参数几乎必然漏键，而漏键的症状是
"节点起来了但行为诡异"，排查成本极高。

重新生成（在 WSL 里执行）：

```bash
STOCK=/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml
OUT=/mnt/e/Deepseek\ Harness/workplace/warehouse_robot/src/warehouse_bringup/config/nav2_params.yaml
cp "$STOCK" "$OUT"
sed -i 's/use_sim_time: false/use_sim_time: true/g' "$OUT"
sed -i 's/max_vel_x: 0.26/max_vel_x: 0.5/' "$OUT"      # PDF §4 明确要求 0.5 m/s
sed -i 's/robot_radius: 0.22/robot_radius: 0.40/' "$OUT"  # 车体 0.55x0.45 + 机械臂包络
```

## 相对官方默认的改动明细

| 参数 | 官方默认 | 我们改成 | 原因 |
| --- | --- | --- | --- |
| 所有 `use_sim_time` | `false` | `true` | 仿真下必须跟随 `/clock`，否则 TF 时间戳与传感器不一致 |
| `controller_server.FollowPath.max_vel_x` | 0.26 | **0.5** | PDF §4：仓库通道内以 0.5 m/s 平稳行驶 |
| `local_costmap/global_costmap.robot_radius` | 0.22 | **0.40** | 本车 0.55×0.45 m 且带机械臂，0.22 会擦碰货架 |
| `amcl.alpha1..alpha5` | 0.2 | **0.02** | 官方值是给**真机噪声里程计**标定的；仿真里程计接近理想，0.2 会让 AMCL 自己撒粒子、不信任里程计，表现为 `map→odom` 缓慢漂移（实测终点真实误差出现 0.378 m 离群，而 Nav2 在 map 系内以 0.25 判成功） |
| `amcl.laser_max_range` / `laser_min_range` | 100.0 / -1.0 | **12.0 / 0.12** | 与实际传感器一致（`gpu_lidar` 量程 0.12~12.0 m）；写 100 会让 AMCL 期待传感器给不出的回波 |
| `amcl.max_beams` | 60 | **90** | 地图结构较细（货架/立柱），多用一些光束提高匹配约束 |
| `amcl.update_min_d` / `update_min_a` | 0.25 / 0.2 | **0.10 / 0.1** | 更频繁地做扫描匹配修正；4 m 行程里默认值只修正十几次 |
| `controller_server.general_goal_checker.xy_goal_tolerance` / `yaw_goal_tolerance` | 0.25 / 0.25 | **0.10 / 0.15** | **最关键的一改**：0.25 意味着"离目标 25 cm 就算到"，实测终点 x 总停在 3.66~3.77（目标 3.9）——是"差一点没到"而非随机漂移。收紧到 0.10 后 x 误差从 0.13~0.24 m 降到 **0.074/0.089 m**。抓取站距按厘米标定，宽容差会直接让 M8 的"导航→抓取"断掉 |
| `dwb_core.FollowPath.xy_goal_tolerance` | 0.25 | **0.10** | DWB 内部的"停稳"判定（`RotateToGoal` 等 critic 依赖），必须与 goal_checker 一致 |

> **尚未隔离的一项**：`amcl.alpha1..alpha5` 由 0.2 改 0.02 是**理论驱动**（理想里程计不该加噪声），
> 但实测无法证明它单独有效 —— 收紧容差后 x 误差已很小（0.07~0.09 m），而 **y 方向仍散布
> 0.16~0.21 m**（历史区间 0.05~0.36）。也就是说：**系统性项已消除，剩下的是横向散布**，
> 其来源未定位（可能来自 DWB 的绕行/朝向误差/定位横向漂移）。
> 对 M8 的直接影响：横向 0.16~0.21 m 远大于抓取站距所需的 ±3 cm，
> **"导航到取货位 → 抓取"必须插入一段视觉伺服微调**（感知已经能给出目标距离），
> 不能依赖导航的绝对精度。

## 还需要人工确认的两项（M4 验收时核对）

1. **AMCL 初始位姿**：仿真里机器人出生在 `(0, 0)`、朝向 `+x`。
   `amcl.set_initial_pose` 需要为 `true` 且 `initial_pose` 与出生点一致，
   否则必须手工在 RViz 里点 "2D Pose Estimate"——自动化验收跑不了。
2. **麦轮侧移**：官方默认是差速底盘配置。本车能横移，若要让 DWB 用上 `vy`，
   需要允许 `max_vel_y > 0`；M4 先按差速行为验收（只要求 0.5 m/s 与定点精度），
   横移能力留给 M6/M8 靠位时再打开，避免一次改太多变量。
