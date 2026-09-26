# 交接说明（M0–M7 已完成，M8 收尾中）

> 本文面向"接手继续做"和"验收评审"两种用途：先给可复现的验收命令，再给已知限制与坑，
> 最后给 M7/M8 的具体入口。技术细节与踩坑记录见 [`../README.md`](../README.md)，
> 里程碑与证据索引见 [`milestones.md`](milestones.md)，接口契约见 [`architecture.md`](architecture.md)。

## 1. 当前状态

| 里程碑 | 状态 | 主要产物 |
| --- | --- | --- |
| M0 基建 | 完成 | 8 个 `warehouse_*` 包、自定义接口、双区同步与构建脚本 |
| M1 架构与拓扑 | 完成 | 拓扑文档 + `bringup.launch.py` 组合启动 + 契约测试 |
| M2 IMU 感知 | 完成 | `warehouse_imu`：协议解析 / 转换 / 传输（含 mock 与真串口 pty 路径） |
| M3 Gazebo 仿真 | 完成 | xacro 整车、仓储 world、麦轮运动学、ros_gz 桥接、ros2_control |
| M4 Nav2 | 完成 | 地图、参数（从官方派生）、两阶段启动的 Nav2 组合 |
| M5 视觉感知 | 完成 | `object_perception_node`：HSV 检箱 + 深度 → `base_link` 位姿 |
| M6 C++ MoveIt2 抓取 | 完成 | `grasp_action_server`（显式状态机）+ MoveIt 配置 + 物证验收 |
| M7 异常容错（§8） | **未开始** | — |
| M8 全链路调度（§9） | **未开始** | — |

## 2. 怎么复现验收（全部在 WSL 内、仓库根目录执行）

```bash
# 一次性跑完 M0→M6 全阶梯（构建+单测 / 仿真 / 导航 / 抓取），产出单一证据文件
WITH_NAV=1 bash tools/wsl_regression.sh          # 约 15~20 分钟
# 证据：evidence/regression-<时间戳>.log，末行给出 PASS/FAIL 与失败级别数

# 单级重跑
bash tools/wsl_build.sh          # M0-M1：colcon build + test + 接口 + xacro 校验
bash tools/wsl_sim_smoke.sh      # M3：时钟/传感器/控制器/麦轮运动学 15 项
bash tools/wsl_nav_smoke.sh      # M4：六生命周期节点 + NavigateToPose 定点精度与限速
bash tools/wsl_grasp_smoke.sh    # M5+M6：感知位姿 → GraspBox → 物证（箱子世界 z 抬升）
```

Windows 侧镜像改动必须 `powershell -ExecutionPolicy Bypass -File tools\sync.ps1 up` 同步到
`~/ros2_ws` 再构建；只 `up` 不 `build` 时 `install(DIRECTORY)` 的配置/launch 不会更新。

### 诊断工具（M6 期间造的，M7 还会用到）

| 工具 | 回答什么问题 |
| --- | --- |
| `tools/arm_workspace.py` | 纯数学正运动学 + 阻尼最小二乘逆解：某位姿可达吗？卡在哪个关节？秒级出结果 |
| `tools/ik_probe.py` | 问 MoveIt：目标位姿为什么非法（有无逆解 / 和谁碰撞，它**点名连杆对**） |
| `tools/gripper_check.py` | 量夹爪静态特性：命令 → 实际行程（含限位钳制、半程特性） |
| `tools/layer_check.py` | 真实订阅者侧分层计数（**不要用 `ros2 topic hz` 当判据**，本机会假阴性） |

## 3. 已知限制与务必知道的坑

1. **验收阈值是标定值，不是随手放宽**：抓取物证阈值 0.02 m（命令抬 0.08、实际带起 ~0.067）；
   夹爪闭合命令 0.056（加大到 0.075 会压穿箱面且抬不起来）；指行程上限 0.07（必须明显大于命令，
   否则被限位钳制后两指只贴住箱面、抬起打滑）。改这些值前先看 `README.md` 的 M6 踩坑清单。
2. **站距是硬约束**：抓取站位 0.47 m（`SPAWN_Y=-0.58`）。机械臂在保持工具水平时收不回来
   （j5/j6 限位），站近了腕部会撞相机；站远了 x≈0.50 就到可达极限。M8 的导航目标点必须满足它。
3. **导航精度**：定点误差 0.250 m（优于 Nav2 默认 0.35 m 容差）。为解开 M6 的机械冲突，
   激光雷达从车体中心线挪到了前侧偏置 `(0.15, -0.14, 0.34)`（**高度不变**，保住扫描平面），
   扫描原点变化是误差由 0.176 m 变差的来源。若更看重导航精度，可把雷达换到别的空位重验。
4. **Nav2 只允许一个实例**：`bringup.launch.py` 的 `start_nav2` 是真接线的。既传
   `start_nav2:=true` 又单独 `ros2 launch nav2.launch.py` 会起两套 Nav2，服务响应互相抢占，
   症状是"只起一半却仍回 SUCCEEDED"。验收脚本因此自己分两阶段起（见第 4 节）。
5. **验收前必须干净起步**：跨轮残留进程会抢同名节点/服务；`/dev/shm` 的 `fastrtps_*` 残留段
   会导致"节点起得来但服务响应丢失"。脚本已内置前置清理 + 清 SHM + 重启 daemon +
   `tools/fastrtps_udp_only.xml`（只用 UDPv4）。手工起栈时建议照做。
6. **机器人上电停在六轴全零位**（肘部奇异）：少数情况下第一次预抓取会失败、靠重试成功。
   本轮实测多为首次成功，但**残余抖动仍在**；建议 M7 加"启动先走到非奇点准备姿态"。
7. **仿真渲染**：`ign gazebo -s -r <world>` + `DISPLAY` + 软件 GL（`LIBGL_ALWAYS_SOFTWARE=1`
   / `GALLIUM_DRIVER=llvmpipe`）。`--headless-rendering` 在 WSL2+OGRE2 下会让 Gazebo abort。
   不设 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib` 则没有 controller_manager（很隐蔽）。
8. **本机 PowerShell 是 5.1**：脚本用 `powershell -ExecutionPolicy Bypass -File` 调用，
   `sync.ps1` 必须存成 UTF-8 **带 BOM**，不能用 `||` / `??`。

9. **底盘几何是硬约束：必须 轮距 > 轴距**（半轮距 0.20 > 半轴距 0.15）。Fortress 默认引擎
   DART 不支持 `fdir1` 方向摩擦，原地转向只能靠"擦地"完成；若半轮距 ≤ 半轴距，
   **轮子照转、车体不转**，而 odom（实测轮速积分）会谎报 yaw，表现为"AMCL 与真值不一致、
   导航原地打转却自认在转"。改底盘尺寸时必须同时改 5 处（urdf / kinematics.py /
   base_driver.yaml / base_driver_node.py / test_kinematics.py）。详见 `docs/milestones.md` 的 M8 小节。
10. **侧移（`linear.y`）在本仿真里不可信**：各向同性摩擦下没有辊子效应，实测伴随 −68° 寄生偏航。
    Nav2 的 DWB 是差速模型（`max_vel_y: 0.0`）从不下发侧移，所以不阻断链路，但**不要拿侧移当证据**。

## 4. M7（异常容错，PDF §8）入口

**已具备的骨架**：`grasp_action_server` 里的显式状态机
（`OPEN_GRIPPER→PRE_GRASP→APPROACH→CLOSE→VERIFY_GRIP→LIFT→[RELEASE]→DONE`）、
`GraspBox.Result.error_code`（`ERROR_NO_TARGET / PLAN_FAILED / COLLISION_RISK / GRIP_SLIP /
CANCELLED`）、`max_attempts` 重试上限、`/perception/detect_object` 服务。

建议顺序（每步都要有故障注入证据）：

1. **打滑/抓空判据升级**：现在用"净开口 vs 空夹位置"判接触，缺力矩/电流维度。
   `GraspBox.Feedback.grip_effort` 已预留字段，接 `joint_states.effort` 或控制器反馈后填充。
2. **视觉重定位**：抓取失败后回到预抓取位姿重新调 `/perception/detect_object` 并修正目标，
   而不是原地重试（当前重试是重新接近同一目标位姿）。
3. **超时与恢复上限**：规划/执行/夹爪各自独立超时，超限后进入安全状态（张开夹爪 + 退回预抓取）。
4. **注入三种故障并验证**（PDF §8 明确要求）：抓空（把箱子挪走）、箱体偏移（改 world 里
   `tote_picking` 的 pose）、超时（把 `plan_timeout` 调到极小）。
5. **启动准备姿态**：消除第 3 节第 6 条的残余抖动。
6. 同时建议接线 `start_task_manager` 之外的 `warehouse_task_manager` 空壳（M8 前先立骨架）。

## 5. M8（全链路调度，PDF §9）入口

`warehouse_msgs` 已有 `SubmitTask.srv` 与 `TaskState.msg`；`bringup.launch.py` 里
`start_task_manager` 开关已声明但未接线。需要：任务队列 + 状态机（接单→导航→抓取→放置→回位）、
Nav2 `NavigateToPose` 与 `GraspBox` 的编排、失败可重入与可取消、以及一条 WMS 指令的端到端证据。

## 6. 等你决策的开放项

1. **底盘驱动的归属**（架构文档 D1/B1）：目前 `base_driver_node` 放在 `warehouse_bringup` 包里。
   若希望"一个包一层职责"，应拆出第 9 个包 `warehouse_base`；这会改动包结构（PDF 要求 8 个包，
   所以当时留在 bringup）。**需要你拍板**。
2. **跨传感器时间基准**（D5）：IMU 用单调时钟戳，仿真时钟与系统时钟存在跳变（实测 −1.1268 s），
   做 EKF/融合时需要统一。M3 已记录，未处理。
3. **导航精度 vs 抓取可达性**：雷达横向偏移换来 M6 的机械可行性、代价是 0.176 → 0.250 m 的定点误差。
   如果你要更保守的导航精度，我可以尝试把雷达移到别的空位后重跑 M4+M6 两级。
4. **是否允许安装额外依赖**：当前 IK 用 KDL（自带、无外部依赖）。若允许 `apt` 安装
   `pick_ik`/`trac_ik`，抓取的数值稳健性会明显改善（KDL 在奇异位形附近不可靠，M6 已两次受害）。
