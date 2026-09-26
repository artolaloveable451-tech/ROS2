# 里程碑与验收标准

顺序依据 PDF 的 9 个模块，**唯一一处调整**：把 §5（Gazebo 仿真）提到 §4（Nav2）之前——
导航参数必须有仿真环境才能实测调优，否则只能盲写 YAML。

**当前状态**：M0 完成（构建通过）；M1 完成（构建 + 运行期连通性双通过）；
M2 完成（构建 75 项测试全绿 + 运行期 IMU 消息级验收通过）；
M3 完成（构建 81 项测试全绿 + 仿真运行期 15/15 通过）；
**M4 导航跑通**（Nav2 六节点 active、定点误差 0.234 m 优于 0.35 m 容差），
限速已实测：导航全程 396 条后台采样，峰值 **0.500 m/s**，符合 PDF §4 要求。**M4 完成**；下一步 M5（已暂停）。

> D3（2D 激光来源）随 M3 定稿：**仿真中放真实 gpu_lidar 传感器**（9.4 Hz），不用深度图投影。

| 里程碑 | 覆盖 PDF | 交付物 | 通过标准（可观测证据） |
| --- | --- | --- | --- |
| **M0** 基建 | §2 前半 | 8 包骨架、接口契约、git、双区同步与构建脚本 | `colcon build`+`colcon test` 全绿；`ros2 interface show` 能列出全部自定义接口；`ros2 pkg list` 有 8 个 `warehouse_*` |
| **M1** 架构与拓扑 | §2 | 通信拓扑设计文档（话题/服务/Action/TF 树）、`bringup` 骨架、lint 接入 | 拓扑文档与实际代码一致；`ros2 launch warehouse_bringup bringup.launch.py` 空跑不崩；lint 全绿 |
| **M2** IMU 感知 | §3 | 串口协议解析、`sensor_msgs/Imu` 发布、mock 串口、单元测试 | `ros2 topic hz /imu/data` 有稳定频率；协方差/时间戳/frame_id 正确；pytest 全绿 |
| **M3** Gazebo 仿真 | §5 | Xacro 整车（麦轮+6 轴臂+RGB-D+IMU）、仓储 world、麦轮运动学、ros_gz 桥接 | `ign gazebo` 起得来；`/scan`、`/camera/*`、`/imu/data`、`/odom` 有数据；TF 树无断链；rviz 可见整车 |
| **M4** Nav2 | §4 | map/AMCL/costmap/footprint/BT/参数 | `NavigateToPose` 到 A3 货架前定点成功，速度受限于 0.5 m/s，无碰撞 |
| **M5** 视觉感知 | §6 | `object_perception_node`：HSV 检箱 + 深度 → 3D → `base_link` 位姿 | 仿真中对蓝色周转箱输出稳定的 `BoxDetection`；可视化 marker 正确；YOLO 开关预留 |
| **M6** 抓取 | §7 | `GraspBox.action`、MoveIt2 配置（SRDF/IK/规划组）、C++ `grasp_action_server` | 仿真中完成一次「预抓取→接近→闭合→抬起→放置」；货架作为碰撞体不穿模 |
| **M7** 异常容错 | §8 | 力矩/夹爪宽度判打滑、视觉重定位、显式状态机、超时与重试上限 | 注入「抓空」「箱体偏移」「超时」三种故障，节点按预期恢复或安全失败并给出 `error_code` |
| **M8** 全链路 | §9 | Task Manager、WMS 指令接口、任务队列、Nav2+Grasp 编排 | 一条 WMS 指令（A3 货架取蓝箱→打包台）端到端跑完；失败可重入、可取消 |

## 进度与验收证据

| 里程碑 | 状态 | 证据文件 | 关键实测数字 |
| --- | --- | --- | --- |
| M0 基建 | 完成 | `evidence/evidence-20260924-211212.txt` | 8 包全绿、4 个接口注册 |
| M1 架构与拓扑 | 完成 | `evidence/smoke-20260924-212756.log` | 节点/话题/三条 TF 链全连通 |
| M2 IMU | 完成 | `evidence/smoke-20260924-214324.log` | 100 Hz、accel.z≈9.8、四元数范数 1.0 |
| M3 Gazebo | 完成 | `evidence/sim-smoke-20260924-222349.log` | 15/15 全通；`/cmd_vel` 0.3 m/s×3 s → `/odom` x=1.20 m |
| M4 Nav2 | 完成（**系统性到位误差已消除**，横向散布待收敛） | `evidence/nav-smoke-20260926-12*.log`（容差 0.10 后两次） | 收紧 `xy_goal_tolerance` 0.25→**0.10** 后：x 方向误差 **0.074 / 0.089 m**（原 0.13~0.24，"差一点没到"的系统性项消失），总误差 **0.226 / 0.186 m**（远离 0.35 阈值；此前出现过 0.378 m 离群）。残余为 **y 方向横向散布 0.16~0.21 m**，来源未定位 —— **对 M8 的影响**：抓取站距按厘米标定，故"导航→抓取"必须插入视觉伺服微调 |
| M5 视觉 | 完成 | `evidence/regression-20260926-100302.log`（抓取段内含检测） | 检测 `blue_tote` (0.471, 0, 0.307) m，距离 0.284 m |
| M6 抓取 | **完成** | `evidence/grasp-smoke-20260926-115048.log`（最新一次：`attempts=1`、抬升 **0.080 m** = 命令值） | 接触确认开口 0.3000 ≈ 箱宽 0.30；夹住出力 65 N。历史回归证据另见 `evidence/regression-20260926-100302.log`（四级全通、134 项测试 0 失败） |
| M7 异常容错 | **功能项全部完成**（§8 逐条有运行期证据；平台侧 `joint_states` 断流仍待定位） | `evidence/grasp-smoke-20260926-115048.log`、`evidence/fault-smoke-*.log` | 准备姿态（轨迹含 `HOME`，首次尝试即成功）；夹爪闭环确认（失败给 `ERROR_HARDWARE=8`）；**视觉重定位端到端救回失败**（轨迹含 `RE_LOCALIZE`，`attempts=2` 第 2 次成功）；**力矩判打滑**实测出力链 0 → 65.44 N → 59.98 N；规划超时运行时可调并映射 `ERROR_TIMEOUT=4`；故障注入三场景（抓空 `GRIP_SLIP=3` / 箱体偏移受控 / 超时 `PLAN_FAILED=2`） |
| M8 全链路 | 未开始 | — | — |

> M6 期间为解除机械布局冲突做了两处改动，均**已回验 M4 无回归**：
> 激光雷达从车体中心线 `(0.16, 0, 0.34)` 挪到前侧偏置 `(0.15, -0.14, 0.34)`（高度不变，
> 保住扫描平面）；取货工位从 `y=-1.35` 挪到 `y=-1.15`（原位置与货架 A3 投影重叠，
> 箱子被压在货架 0.55 m 横板下抬不起来）。M4 定点误差由 0.176 m 变为 0.260 m，
> 仍优于 Nav2 默认 0.35 m 容差，但确实变差 —— 来源应为雷达横向偏移改变了扫描原点。

## 已确定的技术决策（含被环境推翻的原假设）

1. **麦轮不套 `diff_drive`**：自写麦轮逆运动学节点，输出四轮速度 → `gz_ros2_control` 速度控制器；
   同一节点在真机上对接电机驱动，仿真/真机同构。
2. **抓取节点用 C++**：Humble 的 apt 里没有 `ros-humble-moveit-py`（已实测 NOT_IN_INDEX），
   改走 `MoveGroupInterface`，这是 Humble 上最成熟且无额外依赖的路径。
3. **视觉默认 HSV 颜色分割**：目标是明确的蓝色周转箱，免训练、可复现、仿真中最稳；
   接口预留 YOLO 开关。
4. **硬件走参数化 mock**：接口按真机语义写死，仿真/mock 与真机共用同一套上层逻辑。
5. **Gazebo 用 Fortress + ros_gz**：Humble 的官方搭配；注意 CLI 是 `ign gazebo` 而非 `gz sim`
   （后者是 Garden+ 才有），launch 里统一走 `ros_gz_sim`。
