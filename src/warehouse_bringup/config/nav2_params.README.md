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

## 还需要人工确认的两项（M4 验收时核对）

1. **AMCL 初始位姿**：仿真里机器人出生在 `(0, 0)`、朝向 `+x`。
   `amcl.set_initial_pose` 需要为 `true` 且 `initial_pose` 与出生点一致，
   否则必须手工在 RViz 里点 "2D Pose Estimate"——自动化验收跑不了。
2. **麦轮侧移**：官方默认是差速底盘配置。本车能横移，若要让 DWB 用上 `vy`，
   需要允许 `max_vel_y > 0`；M4 先按差速行为验收（只要求 0.5 m/s 与定点精度），
   横移能力留给 M6/M8 靠位时再打开，避免一次改太多变量。
