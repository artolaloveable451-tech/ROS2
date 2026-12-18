# 交接说明（M0–M8 全部完成并通过端到端验收）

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
| M7 异常容错（§8） | 完成 | `grasp_action_server` 的力矩判打滑 / 超时分级 / 重试上限；`tools/wsl_fault_smoke.sh` 三种故障注入 A/B/C 全通过 |
| M8 全链路调度（§9） | 完成 | `task_manager_node` 六态状态机（NAV_TO_SHELF→ALIGNING→GRASPING→NAV_TO_STATION→PLACING→DONE）+ 真伸臂放置；`tools/wsl_task_smoke.sh` 三条物证（搬走 / 落在台面 / 定位保真） |

## 2. 怎么复现验收（全部在 WSL 内、仓库根目录执行）

```bash
# 一次性跑完 M0→M6 阶梯（构建+单测 / 仿真 / 感知+抓取；加 WITH_NAV=1 再含 M4 导航）
WITH_NAV=1 bash tools/wsl_regression.sh          # 约 15~20 分钟
# 证据：evidence/regression-<时间戳>.log，末行给出 PASS/FAIL 与失败级别数
# 注意：回归脚本**不含 M7/M8**（它们是故障注入与端到端链路，各自要跑几百秒），
# 所以 M7/M8 必须单独跑下一节那两条命令，别把 regression 的 PASS 当成全阶梯 PASS。

# 单级重跑
bash tools/wsl_build.sh          # M0-M1：colcon build + test + 接口 + xacro 校验
bash tools/wsl_sim_smoke.sh      # M3：时钟/传感器/控制器/麦轮运动学 15 项
bash tools/wsl_nav_smoke.sh      # M4：六生命周期节点 + NavigateToPose 定点精度与限速
bash tools/wsl_grasp_smoke.sh    # M5+M6：感知位姿 → GraspBox → 物证（箱子世界 z 抬升）
bash tools/wsl_fault_smoke.sh    # M7：故障注入 A（抓空）/ B（箱体偏移）/ C（规划超时）
bash tools/wsl_task_smoke.sh     # M8：一条 WMS 指令端到端（取货→送达→放置）+ 三条物证
```

Windows 侧镜像改动必须 `powershell -ExecutionPolicy Bypass -File tools\sync.ps1 up` 同步到
`~/ros2_ws` 再构建；只 `up` 不 `build` 时 `install(DIRECTORY)` 的配置/launch 不会更新。

### 诊断工具（M6 期间造的，M7 还会用到）

| 工具 | 回答什么问题 |
| --- | --- |
| `tools/arm_workspace.py` | 纯数学正运动学 + 阻尼最小二乘逆解：某位姿可达吗？卡在哪个关节？秒级出结果 |
| `tools/ik_probe.py` | 问 MoveIt：目标位姿为什么非法（有无逆解 / 和谁碰撞，它**点名连杆对**） |
| `tools/gripper_check.py` | 量夹爪静态特性：命令 → 实际行程（含限位钳制、半程特性） |
| `tools/gripper_state.py` | 跑完任务后**夹爪到底松没松**：被动读 `/joint_states`，算开口（0.34 − 左 − 右）与两指位置，2 s 超时；M8 物证二用它挡"举着箱子站在台边也算过" |
| `tools/grasp_pose_probe.py` | 抓取那一刻**末端在真值里到底到了哪**：每秒打印 base 位姿、`tool0` 世界坐标、箱子世界坐标、间距、夹爪开口/出力（被动只读，不驱动任何东西） |
| `tools/stall_monitor.py` | 端到端卡住时分层判因：每秒打印 `/cmd_vel`、`/odom`、`/amcl_pose`、四轮速度、两指开口/出力、近身 0.6 m 内的代价地图致命/内切格数 |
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
   **控制器就绪的判定别用 `ros2 control list_controllers`**：它依赖 ros2 daemon，
   daemon 坏掉时会假失败（日志里四个 controller 全 `Configured and activated`，门却报没就绪），
   2026-10-07 那次还整轮卡死十几分钟。验收脚本已改为读 bringup 日志里四个 spawner 的成功行
   （`CONTROLLER_LOG` 由脚本导出），CLI 只作退化路径。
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
11. **抱着箱子行驶会污染 AMCL**：载荷回波进扫描，里程计与雷达匹配一起被带偏（M8 实测送达段
    AMCL 与真值差 2.5 m，而取货时只差 0.2 m —— 唯一区别就是手里有没有箱子）。
    `nav2_params.yaml` 的 `laser_min_range` 已从 0.12 → 0.60 → **0.85**（箱心约在车前 0.57 m、
    远侧面约 0.72 m，必须整个挡在门限之外）。另外**全局代价地图故意不挂 `obstacle_layer`**
    （只留 `static_layer` + `inflation_layer`）：否则箱子会被标成"机器人所在处即障碍"，
    全局规划对该位姿直接"无解"；局部地图仍保留该层。
12. **打包台台面高度是按臂展反推的，不是随便定的**：臂总长 0.68 m、`base_link` 只在地面上方
    0.075 m，原先 0.75 m 的台面（顶面 0.78 m）**机械臂根本放不上去** —— 放置规划必失败，
    而当时验收只看"位移 > 0.5 m"，所以箱子掉在地上也算过。现在台面 `<pose>0 0 0.32</pose>`
    （顶面 0.35 m），站距 `packing_station,1.6,1.35`（前缘 1.85，离台 0.50 m）+ 前伸 0.60 m
    → 箱心落 y≈1.95。**改台面高度或站距必须同步核对** `place_forward_/place_tool_z_`
    与 `align_tolerance_m`；抬高台面会立刻把放置打回"规划失败"。
13. **抓完必须先倒车**：视觉伺服会把车顶到离货架 0.4 m 以内，而 Nav2 的 `robot_radius` 也是
    0.4 m —— 机器人自己落在致命格里，之后全局规划对它"无解"（症状是"站着不动却说规划失败"）。
    抓取成功后 `_execute` 会 `_drive(-0.07, 0.0, 5.0)` 退约 0.35 m 再走。
14. **物证判据要能被真值证伪**：M8 的两次假通过（箱子掉地上 / 定位偏 2.5 m）都是"只看状态机与
    位移"造成的。写验收时先问"什么情况下这条判据会误判为 PASS"，再用 `ign model ... --pose`
    这类独立真值去对。**同一份代码自报的成功不算证据。**

## 4. M7（异常容错，PDF §8）—— 已完成

**落地内容**（都在 `grasp_action_server` 内，配 `tools/wsl_fault_smoke.sh` 三种注入）：

- 显式状态机 `OPEN_GRIPPER→PRE_GRASP→APPROACH→CLOSE→VERIFY_GRIP→LIFT→[RELEASE]→DONE`，
  每步失败都带 `GraspBox.Result.error_code`（1 无目标 / 2 规划失败 / 3 打滑 / 5 碰撞风险 /
  6 放置失败 / 7 取消 / 8 硬件）。**不能出现 `success=false` 却 `error_code=0`** —— 那等于
  把原因藏起来，M8 排查时真被这个坑过一次。
- **力矩判打滑**：`GraspBox.Feedback.grip_effort` 由指关节 `effort` 填充，抬起后复核
  `grip_effort < slip_effort_drop_ratio(0.5) × 闭合时出力` 即判 `ERROR_GRIP_SLIP`。
  位置判据在这里不够用：箱子滑脱时位置可能还看不出来，出力会先掉下去。
- **失败快照**：记录下发次数与指关节速度（0 = 控制器没出力；非 0 而位置不动 = 机械卡阻），
  这是把"夹爪没动"从"链路故障"里区分出来的唯一手段。
- **重试与重定位**：最多 `max_attempts` 次，重试前重调 `/perception/detect_object` 修目标
  （`relocalize_on_retry`，位移超过 `relocalize_max_shift` 才接受），不是原地撞同一个位姿。
- **超时分级**：规划 10 s / 夹爪 15 s / 稳定 1.5 s 各自独立，超限返回错误码而不是卡死。

**实测证据**：`tools/wsl_fault_smoke.sh` 一次跑 A/B/C 全 PASS —— 抓空得 `GRIP_SLIP=3`；
箱体偏移走重定位后受控恢复；规划超时得 `PLAN_FAILED=2`；三次服务端都没崩。

> 遗留（不影响验收）：抬起后"残余抖动"偶发，靠重试收敛。要根治得在启动时先走到非奇点准备姿态。

## 5. M8（全链路调度，PDF §9）—— 已完成

`warehouse_task_manager/task_manager_node.py` 订 `/wms/submit_task`，内部六态状态机
`NAV_TO_SHELF → ALIGNING → GRASPING → NAV_TO_STATION → PLACING → DONE`；
`bringup.launch.py` 的 `start_task_manager`（以及 `grasp.launch.py`）都已接线 ——
早期版本只起 MoveIt、没 include 抓取服务器，一路跑到 GRASPING 才报 `/grasp_box` 不可用。

- **视觉伺服对准**：不是"导航到站就抓"，而是到位后用检测结果闭环收敛。偏航修正必须是
  `+yaw_error`（写反过一次：越修越偏、目标滑出视野，距离在 0.5↔2.3 m 之间跳）；
  判定同时看距离与**横向居中**（`align_lateral_tolerance_m` 现为 0.015，实测 −0.003 m；
  早先 0.04 且只做转向、横向根本收不进来）。丢目标不判死，原地回扫；
  `SEARCHING` 阶段真扫视而不是 `sleep`。
- **放置 = 真伸臂**（最后一公里的修复）：`release_only` 先 `PLACE_TRANSIT`（抬到台面上方）
  再 `PLACE_LOWER`（下放到落点），然后开夹爪、沿工具轴撤离。落点由
  `place_forward_/place_lateral_/place_tool_z_` 给出，**朝向沿用抓取时的载箱位姿**
  （箱子是侧面夹住的，工具朝向就是箱体姿态，凭空换朝向等于在空中翻箱）。

**三条物证**（`tools/wsl_task_smoke.sh`，缺一条即 FAIL）：

| 物证 | 判据 | 为什么必须有 |
| --- | --- | --- |
| 一 搬走了 | `tote_picking` 位移 > 0.5 m | 状态机自报 DONE 不算数 |
| 二 落在台面 | 1.0≤x≤2.2、1.8≤y≤2.6、z≈0.425±0.1、立正度 > 0.7 | **原来只有物证一**：箱子从 0.45 m 掉到台前地上（真值 z=0.100、侧翻 roll=1.5708）位移 1.8 m，照样 PASS |
| 三 定位保真 | 结束时 AMCL 与 Gazebo 真值误差 < 0.5 m | 原来持箱行驶时 AMCL 偏了约 2.5 m，仍报"到位成功" |

> 物证二/三 是"用真值抓出假通过"之后补的：只看箱子动没动，机器人可以对着完全错误的
> 位姿宣布成功、而箱子躺在地上。真值（`ign model ... --pose`）一查就露。

### 最新验收：2026-10-17 首次三条物证全 PASS

**证据**：`evidence/task-smoke-20261017-185417.log`（一轮约 11 分钟，末行 `结果: PASS`）；
**当前代码对应的那一轮是 `evidence/task-smoke-20261017-223051.log`**（同样是三条全过，
真值 `1.446 2.033 0.425`、立正度 `1.000`，并额外校验了 `夹爪已松开：开口=0.3400 ≥ 0.30`）。
两份证据代码等价：223051 是在"侧面接近"实验回退到正面站位之后跑的，现有配置与它一致。

| 项 | 实测 |
| --- | --- |
| 物证一 | 周转箱位移 > 0.5 m ✓ |
| 物证二 | 真值落在打包台面上（x 1.0~2.2、y 1.8~2.6、z≈0.425、未侧翻）✓ |
| 物证三 | AMCL=(1.624, 1.451) vs Gazebo 真值=(1.588, 1.454)，误差 **0.036 m** ✓ |

同一轮的抓取现场（`/tmp/m8_grasp_probe.log`，按 TF 记录 `tool0` 实际轨迹）：底盘在
(4.738, −0.719)、朝向 −82.6°；末端到 (4.780, **−1.132**, 0.362)，正落在箱子
(4.8, −1.15, 0.375) 附近；夹爪开口 0.3400 → 0.3094 → **0.3049，出力 125.5 N**
夹住，抬到 z=0.482 后带着 **120 N 恒力**走完送货段，贴台闭环
（`贴台：车心 y=1.213 → 1.537 m`）后放下，任务完成。

> **20261007 那轮的"PASS"只依据物证一**，按现在三条判据不算数；20261017-185417 是
> 第一次三条全过。此前连续失败的两处根因与修复：
> ①**横向偏差从不收敛** —— `burst_s` 原来只按距离误差算，距离一到 0.47 m，burst 掉到
> 0.01~0.05 s，转向拿不到作用时间；改成"转向伺服 + 弧长 burst"
> （`arc_m = max(|error|, |yaw_error| * position.x)`）后本轮实测横向 −0.003 m。
> ②**近场幽灵候选** —— 机械臂自身表面回波给出 (0.200, 0.000, 0.450)，比真箱子"更近"
> 被 `min()` 选中，抓取端对着 0.2 m 处合爪；新增 `target_min_distance_m: 0.30` 与
> `target_max_height_m: 0.45→0.40` 双闸门。
> 另外记一笔实测对照：本轮抓取成功时末端 z=0.362，而托盘上表面在 0.30 m、且托盘在前后
> 方向比箱子外伸 7.5 cm —— 合爪位置过低（此前有轮次低到 0.288）容易被托盘前沿挡住，
> 出现"开口停在 0.2840、出力 0.00"的假空夹。`grasp_z_bias` 保留为可配旋钮（默认 0）。

#### 试过但回退的路线：从箱子 0.20 m 面侧向接近

正对 0.30 m 面时指爪开口 0.34 只剩 **2 cm/侧** 余量，理论上是抓取不稳的主因，所以试过把
取货站位改到箱子 −x 侧面（`A3,4.175,-1.150,0.0`，单侧余量 7 cm）。**结果是回退**：

| 尝试 | 实测 | 结论 |
| --- | --- | --- |
| 侧向站位 + 原抓取点 | 横向能收敛到 2.4 cm，但感知采到箱子**下沿**（z≈0.286，箱子占 0.30~0.45），指爪指到箱底，开口在 0.2280/0.2840 之间空夹 | 侧向几何没问题，问题在抓取高度 |
| 抓取点抬高 `grasp_z_offset` = +0.035 / +0.02 | 开口停在 **0.3000**、出力 **60~120 N**（真夹住了） | 抓取判据过了 |
| 同上 + 抬起 | `MoveIt 码 -27`（INVALID_MOTION_PLAN）稳定失败，`lift_retreat` 0.10 与 0.18 都试过；四次台架 3 次尝试全 -27 | 卡在抬起，与相机无关 |

所以最终把 `grasp_z_offset`/`lift_retreat`/A3 站位/台架出生位姿**全部回退到 223051 那套**，
"抬高抓取点"这条线要重开的话，得从**抬起轨迹与规划场景**（而不是抓取高度）方向查。

#### 夹爪偶发「一动不动」：已定位到静摩擦死区并加三道防线（2026-11-10）

历史两种失败签名其实是**同一件事**：

1. `error_code=8 闭合夹爪失败：命令 0.056000 在 15 s 内未产生任何行程（实测 left=-0.000000
   right=-0.000000，开口=0.340000，已下发 100 次）` —— 两指都没动。
2. 开口停在 `0.2840` 或 `0.2280`、出力 0~2 N —— 箱子被推开或空夹。

分指实测（`tools/gripper_probe.py`，只起仿真 + 控制器）给出了根因：

| 命令 | 左指行程 | 右指行程 |
| --- | --- | --- |
| 两指同压 0.028 | 0.0280 m | **0.0000 m** |
| 只给左指 0.028 | 0.0280 m | 0 |
| 只给右指 0.028 | 0 | **0.0280 m** |
| 两指同压 0.056 | 0.0560 m | 0.0560 m |

⇒ 右指卡在「组合命令 + 小行程」这一格的**静摩擦死区**里；单指命令能把它带动。
`0.2840` 这个历史签名就是「左指走满 0.056、右指不动」算出来的开口（0.340 − 0.056），
它恰好落在周转箱宽度附近，于是被误判成"夹住了"，接着抬升把箱子扫翻。

已落地的三道防线（`src/warehouse_manipulation/src/grasp_action_server.cpp`）：

| 防线 | 做法 | 参数 |
| --- | --- | --- |
| 启动预热 | 组合压 → 卡住的那只单独点动 → 组合复验，半行程/全行程各试一次；**尽力而为**，失败只告警不阻断 | `gripper_warmup`（默认 true） |
| 闭合补救 | CLOSE 无响应时先预热再重下闭合命令 | 复用同一函数 |
| 状态新鲜度 | `/joint_states` 超过 0.5 s 没更新就快速失败（不再空等 15 s）；抓取判定前也校验，旧帧会把"抓空"读成"夹住" | `gripper_state_timeout_s`（默认 0.5） |
| 逐指判据 | 夹住必须**两指都动过**（各 ≥ 0.005 m），否则判"抓空"，不再只看平均开口 | `grip_contact_threshold` |

实测（`evidence/grasp-smoke-<最新>.log`）：预热确实报"右指 0"，但继续执行后真实闭合
两指都参与（左 0.0187 m / 右 0.0165 m），开口 0.3049 m ≈ 箱宽 0.30 m，出力 60 N 以上，
`PASS 物证：周转箱被抬离台面 0.106 m`。

残留风险：**启动后第一次夹爪动作仍可能只有左指响应**（预热只能发现、不能根治）；
若真机夹爪出现同样现象，应查该指的命令通道与机械卡滞，而不是改判据。

#### M7 回归修复：预热短超时 + 抓取总预算 + 空夹零行程归类（2026-12-17）

M7 场景 A（抓空）复测时，预热阶段把 180 s 判定窗口耗光：预热每步都用 `gripper_timeout_s`（15 s），
死区时一次预热 = 2 个量级 ×（组合命令 + 左点动 + 右点动）= **90 s**，一次动作两次预热必超时。
已落地三处改动（`src/warehouse_manipulation/src/grasp_action_server.cpp`）：

| 改动 | 做法 | 参数 |
| --- | --- | --- |
| 预热短超时 | `CommandGripper(position, timeout_s)` 增加形参；预热/点动/回全开全部传 `warmup_timeout_s_`；`JogFinger` 的 deadline 同用该值 | `warmup_timeout_s`（默认 2.5 s） |
| 抓取总预算 | 从动作开始计时，超过预算不再开新尝试，按当前失败码返回（保证 M7 的"故障有界返回"） | `grasp_budget_s`（默认 120 s，< 180 s 判定窗口） |
| 空夹零行程归类 | 闭合失败且预热重闭合仍失败时：两指仍停在全开位且无接触力 ⇒ 报 `GRIP_SLIP(3)` "抓空"；否则维持 `HARDWARE(8)` | 复用 `gripper_tolerance` / `min_grip_effort_ratio` |

复测（`evidence/fault-smoke-20261217-223302.log`）：A 场景 `error_code=3 attempts=3 抓空…`、
B 场景 `success=True attempts=2`、C 场景 `error_code=2 预抓取位姿不可达`，
`结果: PASS（三个故障场景均为受控失败/自恢复）`。

#### M6 抓取偶发改成必败的根因：笛卡尔接近段用错了参考系（2026-12-18）

M6 台架抓取出现偶发空夹（APPROACH 末段 2.5~12 N 接触、箱子被推出 4~10 cm）。排查时先以为
是"OMPL 关节空间弧线擦箱"，把接近段改成 `computeCartesianPath` 直线规划，结果三轮全败。
根因是 `computeCartesianPath` 的 waypoint 按 `setPoseReferenceFrame` 的参考系解释，默认值
是机器人模型帧 `base_footprint`（SRDF 虚拟关节挂在 `odom` 下，模型帧落在 `base_footprint`），
而目标位姿在 `base_link` 下 —— 两者原点在 z 上差 0.075 m，直线段一直被解释成低 7.5 cm 的
路径，指爪切进箱子下半部把箱子撞歪，随后空中合爪（开口 0.2280）。修复：`MoveLinear` 里显式
`setPoseReferenceFrame(target.header.frame_id)`（`base_link`），并打印当时参考系与当前/目标位姿。
复测 `evidence/grasp-smoke-20261218-125221.log` PASS（首次尝试即夹住：开口 0.3000、两指各 60 N，
抬离 0.120 m）；`evidence/task-smoke-20261218-125451.log` PASS（三条物证全过，抓取判定
开口 0.3047、两指 60 N）。**注意**：`setPoseTarget(PoseStamped)` 自己会按 header 的 frame 变换，
只有 `computeCartesianPath` 不吃 PoseStamped、只看参考系 —— 这是这一类"只在直线段出错"的坑。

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
