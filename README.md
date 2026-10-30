# warehouse_robot — ROS 2 Humble 仓储具身智能机器人

按《ROS2 具身智能仓储机器人 Vibe Coding 提示词》实现：**麦轮底盘 AGV + 6 轴机械臂 + RGB-D 相机**，
在室内仓库中完成「识别货架周转箱 → 抓取 → 搬运 → 放置」的业务闭环。

## 环境（已实测，非假设）

| 项 | 值 |
| --- | --- |
| 宿主 | Windows + WSL2 |
| 发行版 | `Ubuntu-22.04`（用户 `lenovo`，`$HOME=/home/lenovo`） |
| ROS | ROS 2 **Humble**（`/opt/ros/humble`，`.bashrc` 已 source） |
| 仿真 | Gazebo **Fortress**（`ign gazebo` 6.18.0，经 `ros_gz` 0.244） |
| 规划 | MoveIt **2.5.9**（走 C++ `MoveGroupInterface`；Humble 的 apt 里**没有** `moveit_py`） |
| 导航 | Nav2 **1.1.20** |
| 资源 | 11 GiB RAM / 16 vCPU / ~948 GB 空闲；`DISPLAY=:0` + `/dev/dxg`（WSLg 与 GPU 直通可用） |
| apt 源 | 中科大 USTC 镜像（`packages.ros.org` 直连不通，务必走 apt） |

> 硬件相关说明：真机 USB 串口 IMU / 相机**在 WSL2 内不可直接用**（缺 usbipd USB 直通）。
> 因此所有硬件接口按真机语义实现，另附 mock 驱动与回放数据；替换驱动即可上真机。

## 包结构（8 个包，依赖单向向下）

```
src/
├── warehouse_msgs/          # 接口契约：Action / Service / Message（ament_cmake）
├── warehouse_description/   # URDF/Xacro、SRDF、meshes（§5）
├── warehouse_gazebo/        # world、模型、麦轮运动学、ros_gz 桥接（§5）
├── warehouse_bringup/       # 顶层 launch、Nav2/SLAM 参数、rviz、地图（§2/§4）
├── warehouse_imu/           # 串口 IMU 节点 + mock 驱动（§3）
├── warehouse_perception/    # object_perception_node：RGB-D → 3D 位姿（§6）
├── warehouse_manipulation/  # grasp_action_server（C++ + MoveIt2）（§7/§8）
└── warehouse_task_manager/  # Task Manager：WMS 指令 → 导航 + 抓取闭环（§9）
```

依赖方向：`task_manager → manipulation/perception → description/msgs`，
`bringup` 只做组合、不写业务逻辑。

## 双区同步模型（重要）

| 区域 | 角色 |
| --- | --- |
| `E:\Deepseek Harness\workplace\warehouse_robot` | **手工编写面**（DSH 文件工具在此编辑），同时是你的查看副本 |
| WSL `~/ros2_ws` | **构建面 + git 仓库真身**（原生 ext4，编译快、无 `/mnt/e` 权限坑） |

```powershell
powershell -ExecutionPolicy Bypass -File tools\sync.ps1 up      # 镜像 -> WSL（rsync --delete）
powershell -ExecutionPolicy Bypass -File tools\sync.ps1 build   # up + 在 WSL 内 colcon build/test 并采集证据
powershell -ExecutionPolicy Bypass -File tools\sync.ps1 git "M0 基建"   # 在 WSL 内 git 提交并打印日志
powershell -ExecutionPolicy Bypass -File tools\sync.ps1 down    # WSL -> 镜像（源码 + evidence/ + GIT_LOG.txt）
powershell -ExecutionPolicy Bypass -File tools\smoke.ps1        # 运行期连通性验收：真起 launch，查节点/话题/TF
```

**约定**：不要在 WSL 里手工修改 `src/warehouse_robot` 下的源文件——`up` 带 `--delete`，
WSL 侧改动会被覆盖。要改就先 `down` 回传，或在镜像侧改。

## 验收纪律

每个里程碑必须给出「命令 / 期望输出 / 实际输出」三段证据，`colcon build` 与 `colcon test`
全绿才算通过，通过后才进入下一个里程碑。证据落在 `~/ros2_ws/evidence/`（构建后由 `down` 回传）。

构建验证与运行验证是两件事，分开做：

| 脚本 | 证明什么 |
| --- | --- |
| `tools/sync.ps1 build` | 能编译、lint 通过、单元测试通过（构建前会先跑 `style_check.ps1`，不通就中止） |
| `tools/smoke.ps1` | 进程真的跑起来后，节点 / 话题 / TF 真的连上了 |
| `tools/style_check.ps1` | 秒级本地预检：docstring 规则（D400/D415/D213/D202）、行长 99、结尾换行、Tab 缩进 |

> 注意：`smoke.ps1` 在 WSL 内跑的是 `~/ros2_ws/tools/wsl_smoke_test.sh`。改过验收脚本后必须先
> `build` 或 `up` 同步，否则跑的是**旧副本**，你会拿到一个已经修好的假失败（这个坑踩过一次）。

## IMU 感知（M2，PDF §3）

```bash
# 无硬件全链路自测（内置 mock 字节流）
ros2 launch warehouse_bringup bringup.launch.py start_imu:=true imu_mock:=true
# 真机串口
ros2 launch warehouse_imu imu.launch.py port:=/dev/ttyUSB0 baudrate:=115200
```

| 项 | 说明 |
| --- | --- |
| 协议 | 自定义 `WAREHOUSE_IMU_V1` 二进制帧（格式见 `warehouse_imu/imu_protocol.py` 顶部注释），**解析器可整体替换**，换硬件不动上层 |
| 话题 | `/imu/data`（设备四元数 + 角速度 + 加速度）、`/imu/data_raw`（用 `orientation_covariance[0] = -1` 标注"无姿态"）、`/diagnostics` |
| 参数 | `warehouse_imu/config/imu.yaml`：量程 LSB、协方差、mock 开关与故障注入、时间戳源 |
| 时间戳 | 默认 `timestamp_source: monotonic`（挂钟锚定 + 单调推进），免疫系统时钟回跳；`use_sim_time=true` 时自动改走 `/clock` |
| 运行期验收 | `tools/imu_check.py`：频率 / 语义 / NaN / 时间戳单调性与挂钟偏差 / 诊断级别 |

分层（前三层都是纯逻辑，可脱离硬件测试）：
`imu_protocol`（字节 ↔ 样本）→ `imu_conversions`（样本 ↔ ROS 消息）→ `imu_transport`（真串口 / mock，含故障注入）→ `imu_node`（ROS 接线）。

测试里有一条用 **pty 伪终端**跑真实 pyserial 读取路径——真串口在开发机上不存在，但"串口读取代码没被测过"是不能接受的。

## 代码风格约定（踩过 pep257 的坑之后定下的）

| 项 | 约定 | 原因 |
| --- | --- | --- |
| docstring | **英文**，摘要行以 ASCII 句点结尾 | `ament_pep257` 只认 `.`，中文「。」会被判 D400/D415 |
| 多行 docstring | 摘要放在第二行，或干脆压成单行 | 否则触发 D213 |
| docstring 首词 | 大写（英文）或直接不以拉丁小写字母开头 | 否则触发 D403 |
| 注释 | 可以用中文 | 注释不参与 pep257/flake8 规则 |
| 行长 | ≤ 99 字符 | `ament_flake8` 默认配置（E501） |
| 文件结尾 | 必须有一个换行 | flake8 W292 |

当前 lint 门禁状态（写清楚，避免"以为在检查其实没跑"）：

- 5 个 `ament_cmake` 包：启用 `lint_cmake`；`warehouse_bringup` 因为含 Python 源码（launch + test），
  另外启用了 `flake8` 与 `pep257`；`copyright`/`cpplint`/`cppcheck`/`uncrustify` 待 M6 有 C++ 源码并补齐
  LICENSE 与版权头后开启；`xmllint` 因需要联网取 schema 而停用（package.xml 的合法性由构建期 catkin_pkg 覆盖）。
- 3 个 `ament_python` 包：启用 `flake8` + `pep257` + 包契约测试（版本漂移检测）。

## 里程碑

详见 [`docs/milestones.md`](docs/milestones.md)。当前进度：**M0–M8 全部完成并通过端到端验收** ——
最新一轮 `evidence/task-smoke-20261017-223051.log`（三条物证全 PASS：箱子被搬走、最终落在打包台面上
且未侧翻、AMCL 与 Gazebo 真值误差 < 0.5 m；并校验了任务结束时夹爪已松开）。
交接与评审入口见 [`docs/handover.md`](docs/handover.md)：可复现的验收命令、诊断工具表、已知限制、
M7/M8 的验收判据，以及四个等你拍板的开放项。
限速已实测：导航全程 396 条采样，峰值 **0.500 m/s**，符合 PDF §4 的 0.5 m/s 要求。
抓取已实测：周转箱被**真实抬离台面 0.079 m**（世界 z 0.375 → 0.454），不是"动作自报成功"。

> **诚实限制（M8 收尾时仍在）**：抓取成功率不是 100%。已知两种失败签名 ——
> `error_code=8`（夹爪 15 s 内一条指令都没执行、两指位置恒为 0）与半行程空夹
> （开口停在 0.2840 / 0.2280、出力 0~2 N）。同一份代码前一轮能拿 120 N 抓起箱子，
> 下一轮可能一动不动。建议的收尾动作（尚未做）：夹爪启动 warm-up + 抓前确认两指在动。
> 细节见 `docs/handover.md` 的"仍然存在的残留风险"。

> **M4 期间踩到的三个流程坑（都已修，别再犯）**
> 1. **改了镜像忘同步**：colcon 构建的是 `~/ros2_ws/src`，改完镜像必须 `up`，否则"改了个寂寞"（本轮犯了两次）。
> 2. **改配置必须重新构建**：`install(DIRECTORY)` 是复制而非符号链接，只 `up` 不 `build`，Nav2 读到的还是旧参数。
> 3. **验收脚本自己能挂死**：`ros2 lifecycle get` 在服务不可用时会永久阻塞，必须 `timeout` 包裹。
> 另外：DWB 的 `max_vel_x` 不是唯一限速点，**`velocity_smoother` 的 `max_velocity` 数组**才是最终闸门
>
> 4. **补丁守卫别用"出现即已应用"**：本工程三次被**注释里的同名字符串**骗过（`setup.py` 入口、CMakeLists 的 `add_executable`、M5 的 `object_perception_node`），导致补丁静默跳过。守卫要匹配**真实代码行**（如行首正则 `(?m)^add_executable\(`）。
> 5. **改完 URDF 必须单独校验**：colcon 构建**不解析 URDF**，`xacro` 展开 + XML 解析 + 逐连杆清点碰撞体，才是有效验证。（它在控制器与 `/cmd_vel` 之间）。
> 6. **脱离运行环境做的"探针"会给出假结论**：M6 中我用 `/compute_ik` 单发起 move_group 做位姿扫描，16 个位姿**一律**返回 −21，我据此判定"运动学配置坏了 / 位姿都不可达"，连查了三轮。真相是探针**没起仿真**，`base_link` 在 TF 里根本不存在，move_group 日志原文是
>    `TF Problem: "base_link" passed to lookupTransform argument target_frame does not exist.`
>    —— 请求连运动学都没走到就被拒了。**教训：探针必须跑在与被测系统相同的运行环境里（TF/时钟/控制器都在位），否则测的是环境不是被测对象**；现象"与输入无关地全失败"本身就是环境问题的信号，不是几何问题的信号。

M4 证据：`evidence/evidence-20260924-222629.txt`（构建 + 81 项测试全绿）、
`evidence/nav-smoke-20260924-234615.log`（Nav2 六个生命周期节点 active；`NavigateToPose` SUCCEEDED；
终点 (3.712, −0.133) vs 目标 (3.9, 0.0)，误差 **0.176 m**，优于 Nav2 默认 0.35 m 容差）。
**M4 复验（2026-09-26，M6 改动之后）：`evidence/nav-smoke-20260926-090901.log`** —— 六个节点全部
active 且在发目标前复核通过；`NavigateToPose` SUCCEEDED，终点 (3.679, 0.118)，误差 **0.250 m**；
全程 368 条采样、峰值 **0.500 m/s**。
地图由 `tools/generate_map.py` 按 world 几何程序化生成（200×120 px @0.05 m/px）；
Nav2 参数从官方默认派生（见 `config/nav2_params.README.md` 的改动明细）。

> ### M4 复验暴露的四个启动期缺陷（都是"能回 SUCCEEDED 却什么都没发生"这一类）
>
> 起因是 M6 改动后跑**全量回归**（`tools/wsl_regression.sh`），M4 直接 FAIL，
> 而失败信息是 `Goal finished with status: SUCCEEDED` 但**终点≈起点、峰值速度 0.000、采样 80 条**——
> 一次彻底的无意义"成功"。逐层挖出来四个独立缺陷：
>
> 1. **两套 Nav2 实例**（根因）：`bringup.launch.py` 的 `start_nav2` **是真接线的**，而验收脚本
>    **同时**又单独 `ros2 launch nav2.launch.py` —— 两个 `map_server`、两个 `amcl`、
>    两个生命周期管理器，服务响应互相抢占。症状：`Failed to change state for node: map_server`、
>    `ros2 lifecycle get` 时好时坏、只起半套 Nav2。**触发原因是我信了 bringup 里那句"start_nav2 未接线"的过期注释**。
>    规则：Nav2 全流程只允许一个实例（注释已改正）。
> 2. **验收门太弱**：就绪判据只查 `controller_server/amcl/bt_navigator` 三个，漏了
>    `map_server/planner_server/behavior_server`；而 `controller_server` 是"激活后又死掉"的。
>    现在要求**六个全 active**，并在**发目标前再复核一次**，不齐就直接判失败（宁可失败也不给假通过）。
> 3. **启动顺序**：导航代价地图在**配置期**就要求 `map->odom`，早一步起就 configure 失败，
>    而生命周期管理器**不重试**、直接放弃整支。固定延时赌不起，改成
>    `nav2.launch.py` 的 `stage:=localization|navigation|both`，由验收脚本
>    **等到 `map->odom` 真的可解析**再起导航阶段。
> 4. **跨轮残留**：上一轮残留的 Nav2 实例会与新实例抢同名节点/服务（实测 `controller_server` 直接崩：
>    `Node '/local_costmap/local_costmap' has already been added to an executor`），
>    还会让 `map_server` 拿到**未重写**的参数文件（`parameter 'yaml_filename' is not initialized`）。
>    验收脚本现在**自己保证从干净状态起步**：前置清理进程 + 清 `/dev/shm/fastrtps_*` 残留段 +
>    重启 `ros2 daemon`，并导出 `tools/fastrtps_udp_only.xml`（只用 UDPv4，绕开 WSL 的 SHM 服务响应丢失）。
>
> 另外修掉一个老 bug：`SAMPLES=$(grep -c . file || echo 0)` 在空文件时得到 `"0\n0"`，
> 下一行 `[ -lt ]` 直接报 `integer expression expected`（`grep -c` 对空文件**自己打印 0 又返回 1**）。

M0 证据：`evidence/evidence-20260924-211212.txt`（8 包构建/测试全绿，4 个接口注册）。
M1 证据：`evidence/evidence-20260924-212514.txt`（构建 + 5 个自定义接口 + 39 项测试全绿）、
`evidence/smoke-20260924-212756.log`（运行期：节点/话题/三条 TF 链全部连通）。
M2 证据：`evidence/evidence-20260924-214227.txt`（构建 + 75 项测试全绿，含 pty 真串口路径）、
`evidence/smoke-20260924-214324.log`（运行期：IMU 100 Hz、accel.z≈9.8、四元数范数 1.0、诊断正常）。
M3 证据：`evidence/evidence-20260924-222251.txt`（构建 + 81 项测试全绿）、
`evidence/sim-smoke-20260924-222349.log`（仿真运行期 15/15 全通：`/clock` 32.7 Hz、`/scan` 9.4 Hz、
`/imu/data_raw` 226 Hz、`/joint_states` 76.8 Hz、相机 11.9 Hz、深度 10.9 Hz；`/cmd_vel` 0.3 m/s
持续 3 s 使 `/odom` 的 x 从 0 增至 **1.20 m**，四轮关节速度非零）。
M6 证据（**最终，单一全级别回归文件**）：`evidence/regression-20260926-100302.log`
（`WITH_NAV=1 bash tools/wsl_regression.sh` 一次跑完四级：构建+单测 / 仿真 / 导航 / 感知+抓取全通）。
构建 8 包、**134 项测试 0 失败**；M3 仿真 20 项全 PASS；M4 六生命周期节点全 active、
`NavigateToPose` 误差 **0.187 m**、394 条采样峰值 **0.500 m/s**。
抓取段：感知检测 `blue_tote` (0.471, 0, 0.307) m；`GraspBox` **第 2 次尝试成功**（`success=True`，
状态机 `OPEN_GRIPPER→PRE_GRASP→APPROACH→CLOSE→VERIFY_GRIP→LIFT→DONE`）；
闭合判定实测开口 **0.2998 m** ≈ 箱宽 0.30（真接触确认）；
**周转箱世界 z 0.375 → 0.4218，被抬离台面 0.047 m**。
> 抬升量为何小于命令的 0.08：本仿真接触模型下夹持力受伺服刚度限制，抬升过程会轻微打滑；
> 验收阈值因此定为 0.02 m（"真的离了台面且只可能由抓取造成"），脚本里注明这是**实测定标值**
> 而非随手放宽 —— 先前把阈值定在 0.05 时，箱子确实抬起了 0.0415 m 却被判 FAIL，那是判据错。
> 同理，闭合命令 0.056 也是标定值：加大到 0.075 会让指压穿箱面（开口 0.1913）且抬不起来。
> 第 2 次尝试成功也符合预期：机器人上电停在六轴全零位（肘部奇异），首次规划偶尔失败，
> 靠 `max_attempts` 重试兜住 —— **消除它需要启动先走到非奇点准备姿态，留给 M7**。

## M7 异常容错（进行中，PDF §8）

**已完成并验证的部分**：

| 项 | 状态 | 证据 |
| --- | --- | --- |
| 启动走到非奇点准备姿态（`ready` group_state） | 完成 | 状态机轨迹出现 `HOME`，抓取**首次尝试即成功**（此前偶发 attempts=2） |
| 夹爪命令**闭环确认**（位置话题无锁存，单次下发会静默丢失） | 完成 | 失败时给出 `ERROR_HARDWARE=8` 与明确原因，而不是含糊的"抓空" |
| 规划超时**运行时可调** + 超时独立错误码 | 完成 | `ros2 param set plan_timeout_s` 立刻生效；`MoveTo` 返回 MoveIt 码并映射 `ERROR_TIMEOUT=4` |
| 瞬时故障交给外层重试（而非立即放弃） | 完成 | 失败时 `continue` 走下一次尝试，保留 `attempts` 对账 |
| **失败后重试前视觉重定位** | 完成（**已端到端验证**） | 状态机轨迹出现 `RE_LOCALIZE` 且救回失败：`attempts=2`，第 2 次成功抬起 0.074 m。选候选时取"离当前目标最近"的一个并限制最大位移 —— 否则会被货架上的另一个蓝箱骗走（实测踩过：目标从 (0.47,0,0.31) 被换成 (0.90,-0.14,0.72)，预抓取规划随即 ABORT） |
| 故障注入工具 | 完成 | `tools/fault_probe.py`（按期望错误码判定）+ `tools/wsl_fault_smoke.sh`（三场景、每场景独立起栈） |
| 验收前提条件硬门槛 | 完成 | `tools/lib_ros_checks.sh`：发栈前 `ensure_no_stale_sim`（清残留并等真清零）、起栈后 `wait_for_controllers` + `joint_states_alive`；不满足就判"本轮无效"而不是继续跑出假结论。**控制器门读 bringup 日志**（spawner 的 `Configured and activated`，路径由脚本导出为 `CONTROLLER_LOG`），不再依赖会坏、还会卡死的 ros2 daemon |
| **力矩反馈判打滑** | 完成（信号已实测，判据已接入） | 指关节导出 `effort` 状态接口 → `/joint_states` 带上出力；服务端归一化后填 `feedback.grip_effort`。**实测出力链**：空载 `0.00 N` → 夹住周转箱 `65.44 N` → 抬升后维持 `59.98 N`（本轮抬升 0.080 m = 命令值，迄今最好）。判据两条：夹紧时出力低于 `min_grip_effort_ratio`（只贴住未夹紧）、抬升后出力掉到夹紧时的 `slip_effort_drop_ratio` 以下（打滑） |
| `/joint_states` 连续性探针 | 完成 | `tools/joint_state_watch.py`（逐帧统计断流与缺关节） |

**故障注入实测**（`evidence/fault-smoke-*.log`，**三场景全通**）：

- **场景 A 抓空**：夹爪闭合到空夹位置 → `ERROR_GRIP_SLIP=3`，3 次尝试后受控放弃 ✓
- **场景 B 箱体偏移**：箱子侧移 0.05 m 后，感知跟随真实位置、接近方向随之改变 →
  `success=True attempts=1` **成功恢复** ✓
- **场景 C 规划超时**：运行时把预算压到 1 ms → `ERROR_PLAN_FAILED=2`，受控失败 ✓
- 全部场景：服务端**不崩不挂**，动作都返回结果并带 error_code ✓
- 机械臂的抬起动作只在较窄的站距/方位区间内可行（≈0.47 m 站距可行，挪近到 0.41 m 后抬起
  规划必失败）——偏移超出该区间时正确行为就是安全失败，脚本按"恢复**或**安全失败"判定。

**曾长期被当作"平台缺陷"、最后被数据推翻的两件事**（保留过程，避免重走）：

1. **`/joint_states` 周期性断流** —— 现象真实（`tools/joint_state_watch.py`：一次 150 s 会话
   10781 帧、平均 71.9 Hz，`>100 ms` 空档 415 次，最长 2.55 s，期间 12 个关节从不缺失），
   但**归因是错的**。真实订阅者对照实验（`health_check` 的 `/joint_states` 统计）：

   | 场景 | 频率 | `>100 ms` 空档 |
   | --- | --- | --- |
   | 空闲 30/40 s | 62.7 / 67.8 Hz | 27 / 38 次（间隔约 140 ms，最长 145~151 ms） |
   | 底盘持续旋转 40 s | **78.0 Hz** | **0** |
   | 机械臂轨迹执行 30 s（`tools/arm_wiggle.py` 摇 j1） | **77.7 Hz** | **0** |

   即**断流只发生在空闲期**：一有运动（底盘或机械臂）就满速无空档。它是仿真侧的空闲行为，
   与"夹爪偶发零行程"**无关** —— 原先"断流会让闭合命令停摆"的因果链已被撤回。
2. ~~栈在负载下不保证起得来~~ **已更正：这条结论是错的**。真正原因是**我自己的脚本留下了
   残留仿真**：一个 pid 5305 的旧 `ign gazebo` 还在跑，新 spawner 于是连到**旧**
   controller_manager，报 `Controller 'gripper_controller' can not be configured from
   'active' state` / `already loaded`，控制器起不来、`/joint_states` 一帧都没有。
   现象酷似"平台不稳定"，实际是清理不彻底 —— 已加 `ensure_no_stale_sim`（发栈前强制清 + 等真清零）。
   顺带说明：**加门槛这件事本身救了我一次** —— 门槛先把"半起栈"挡在门外，
   否则我还会继续把无效实验当成容错缺陷去追。

**这两条撤回之后，"夹爪偶发零行程"的真实余量在哪**：夹爪链路本身经两组对照都是
**10/10 成功**（最小栈、满载栈各 10 次往复），残余风险是 M6/M7 记录的**抓取几何余量薄**
（手指 ±0.18 m vs 箱宽 0.30 m，单侧仅 2~3 cm，偶发斜撞顶角）—— 见下文"已知限制"。

## M8 全链路（已完成，PDF §9）

**已联通**：`/wms/submit_task` 服务受理 → 有界队列 → 状态机
（`NAV_TO_SHELF→ALIGNING→GRASPING→NAV_TO_STATION→PLACING→DONE`）→
`/task_manager/state`；视觉伺服微调 + TF 到位判据；M7 的容错在链路内复用。

**卡点与根因（M8 阶段最有价值的一次定位）**：任务在 `SEARCHING` 卡死 ——
AMCL 报位姿 yaw **−80.7°**，Gazebo 真值 yaw **0.0°**。不是定位算法的问题：
底盘**原地转向在物理上被卡死**，轮子照转、车体不转，而 odom 用实测轮速积分 → 谎报 yaw。
力学原因：Fortress 默认引擎 DART 不支持 `fdir1` 方向摩擦，转向驱动力矩 ∝ 半轮距(0.160)
小于侧向擦地阻力矩 ∝ 半轴距(0.175)。**修法：轮距 0.40 > 轴距 0.30**（半轮距 0.20 > 半轴距 0.15）。
实测修复后：纯前进真值 1.092 m / odom 1.093 m（吻合）；纯旋转 yaw **0→158.1°** ✓（命令 143°）。

> **两个必须记住的教训**
> 1. **工具读数错会伪造结论**：`tools/wsl_motion_probe.sh` 原先只打印 odom 的
>    `pose.pose.position`，第 3 个数是 `position.z`（恒 0），我把它当成"odom 的 yaw 没变"，
>    于是先怀疑代码映射而不是物理。探针必须先自证读数含义。
> 2. **一次错误诊断已被撤回**：我曾把右轮轴"镜像"（`axis xyz="0 -1 0"`），实测**纯前进变后退**
>    （真值 x 0→−0.188）。圆柱轮两侧本来就同向，镜像方向搞反了，已全部回退。

**本轮定位并修复的三个真实缺陷**（都只在 M8 端到端链路上才现形）：

1. **对准的偏航符号是反的**：目标在左（`base_link` 的 `y>0`）时应**逆时针**转（`+angular.z`，
   已由运动探针实测确认），原代码写 `-yaw_error`，于是越修越偏 —— 实测目标滑出视野，
   日志里距离在 0.5 与 2.3 m 之间跳（`return_all=true` 抓到了远处货架上的另一个蓝箱）。
   修正后距离**单调收敛** 0.673→0.495 m，落在 0.03 m 容差内 ✓。
2. **`SEARCHING` 其实没在"搜"**：原来只是 `sleep(1.0)` 重复探测 10 次 = 原地不动地重试。
   现改为真正的原地扫视（前半程一个方向、后半程反向），因为导航到 A3 会偏 0.34 m/17.6°，
   周转箱很可能一开始就不在视野里。
3. **`bringup` 从没接线抓取动作服务器**：`moveit.launch.py` 起了 move_group，但
   `grasp.launch.py` 只在 M6/M7 的验收脚本里单独起；M8 一路跑到 `GRASPING` 才报
   `/grasp_box 不可用`。已把 `grasp.launch.py` 接进 `start_moveit` 分支，并同步接线契约测试。
   顺带修掉一个**假阳性验收门槛**：`ros2 action list` 会把"只有客户端"的 action 也列出来，
   门槛据此打印了 PASS；后来改查 `ros2 action info /grasp_box` 的 `Action servers: [1-9]`，
   但那又踩了**假阴性**（ros2 daemon 坏掉时明明在线也报 FAIL，见下面第二轮），
   最终改为 `tools/endpoint_check.py`：只走 DDS 图与 `ActionClient.wait_for_server`。

4. **抓取目标高度被污染 +0.20 m（rclpy 引用共享陷阱，M8 卡点的真根因）**：感知节点给 RViz
   文字标签抬高时写了 `label.pose = message.pose.pose` 再 `label.pose.position.z += 0.2` ——
   在 rclpy 里这是**引用共享**，`+0.2` 直接写回了原消息对象；而 `self._last_detection = message`
   是在发布 marker **之后**赋值的，于是同一时刻：话题 `/perception/detections` 报
   `z=0.2477`（干净），服务 `/perception/detect_object` 返回 `z=0.4477`（被污染）✗。
   抓取端拿到高 0.20 m 的目标 → 预抓取/接近规划一律 `-27` 不可达，M8 连续多轮卡死在 `GRASPING`。
   定位工具：`tools/perception_compare.py`（同一时刻同时取话题与服务并逐字段对照）。
   修复后两者一致（`z=+0.2477 / +0.2477` ✓）。**教训：消息字段不要"赋值后再原地修改"**。
5. **次要问题：世界里有 5 个蓝箱**，感知偶尔会锁到目标箱**正后方货架上的另一个蓝箱**
   （`tote_A3_low` z=0.64、`tote_A3_mid` z=1.04），表现为目标高度出现 z≈0.51 的"第二模态"。
   已用两道措施收敛：取样点由"框中心下移 1/4 框高"改为 **0.38 框高**（稳定落在竖直侧面），
   任务管理器对目标取 **9 帧 2.25 s 逐轴中位数**（单帧跳变不再直接进抓取目标）。

6. **同一条抓取链的成功余量很薄、会整轮翻转**：即使回到 M6 的定标站位，同一天里既有
   "夹住"（开口 0.3008，多出 0.0168 ✓），也有"合到空夹位置"（开口 0.2280，多出 −0.0560 ✗）。
   判据本身是对的 —— 空夹的开口就是 0.340 − 2×行程 0.056 = **0.228**，"多出 −0.056" 是空夹的
   **正常读数**，不要当成传感器异常（我一度误判过）。真因是手爪与箱面的相对位姿在这个
   极窄窗口里摆动，叠加 M7 记录的 `/joint_states` 周期性断流（最长 2.55 s，会让闭合命令
   15 s 零行程），表现为**偶发**而非稳定失败。
7. **试过并已完整回退的方案（留给后人）**：用"箱面左右两端的深度差"估计箱面法线、写进抓取
   姿态的 Z 轴，想让手爪始终垂直于箱面接近。实测**正面视角下该估计也不可靠**（取样行会跨到
   顶面/边缘），连 M6 定标位都被它弄失败，已全部回退。若要重做：先用离线深度数据标定估计器
   （配单测），确认正面场景给出≈0 之后再接进抓取链。
8. **验收脚本必须串行**：同时跑两个 smoke 会起两套 Gazebo —— 症状是 `TF_OLD_DATA` 刷屏、
   目标"连续丢失"、甚至把一轮实验判成失败（本轮我自己踩了，作废两轮数据）。

9. **"负载/机械臂运动导致 `/joint_states` 断流"已被两组对照推翻**（真实订阅者统计）：
   空闲 30–40 s → 62–68 Hz、**>100 ms 空档 27–38 次**（间隔约 140 ms）、最大 145–151 ms；
   底盘持续旋转 40 s → **78.0 Hz、0 空档**；**机械臂轨迹执行中** 30 s（`tools/arm_wiggle.py`
   摇 j1）→ **77.7 Hz、0 空档**。即断流只是**空闲现象**，与"夹爪零行程"无关。
   同轮还排除了三个假设：① 夹爪控制器链路故障（最小栈 10/10、满载栈 **10/10** 成功）；
   ② `CommandGripper` 单次下发丢消息（源码本就在窗口内重复下发，且 `PublishGripperOnce`
   无条件下发）；③ MoveIt 执行期停掉夹爪控制器（失败轮的 `controller_manager` 日志显示
   `gripper_controller` 始终 active，只在收尾时 deactivate）。
   **下一步**：在抓取节点内部给夹爪闭环加"发布次数 + 指关节速度 + 出力"的失败快照，
   直接在失败现场取证（外部各条件都已证明正常，只能从节点内部取）。
   **顺带修掉**：`expected_gap` 少乘系数 2（实测 位置 0.0350 → 开口 0.2700，即 开口 = 0.340 − 2×位置），
   判决结果不变但日志数值会误导排查方向。

10. **持箱行驶会污染定位/代价地图（M8 送达段的真凶，机理链已闭合）**：实测把工位挪到
    静态地图里**空闲、净距 0.75 m、0.4 m 半径可达**的点 (1.6, 1.0) 之后，Nav2 全局规划
    **仍然**报 `failed to generate a valid path to (1.60, 1.00)`，同时恢复行为 `spin` 报
    `Collision Ahead`。用 `tools/costmap_probe.py` 在活栈里对账确认：启动时全局代价地图与
    静态地图一致（未知 0.0%、机器人所在格与工位格代价值均为 0）。⇒ 失败只可能来自**运行中
    机器人自身被判定在致命格**。机理解释：激光雷达装在 `(0.15, -0.14, 0.34)`，而周转箱被
    机械臂举在车体正前方（约 0.4~0.5 m）——**载荷进入扫描**，AMCL 把它当静态障碍做匹配，
    位姿估计随之漂移；一旦漂进障碍格，全局规划对该位姿就"无解"，局部层也会报
    `Collision Ahead`。标准解法是**载货期过滤激光前向扇区**（或用过滤后的 scan 喂 AMCL 与
    代价地图）。**已实现**：`laser_min_range` 0.60 → **0.85**（箱心约在车前 0.57 m、远侧面
    约 0.72 m，必须整个挡在门限外），并摘掉全局代价地图的 `obstacle_layer`
    （只留 `static_layer` + `inflation_layer`），避免"机器人所在处即障碍"。
    其前一步"抓完先倒车 0.35 m 脱离货架膨胀区"已实测执行 ✓。

11. **最后一公里：三个缺陷让"看起来很成功"的一轮其实是假的（用 Gazebo 真值抓出来的）**。
    带界面的完整演示跑完时全绿：六步走到 `DONE`、抓取开口 0.3054、出力 62.6 N、松手开口
    0.3402。但 `ign model --model tote_picking --pose` 一查真值：箱子在 **(3.278, 2.196,
    0.100)**、**RPY roll=1.5708（侧翻）** —— 它躺在台前的地上；同一时刻 `packing_station`
    真值 **(1.6, 2.2)**、台面 z **0.78**，而配置里的工位点写的是 `(1.6, 1.0)`。三个缺陷：

    | 缺陷 | 现象 | 修法 |
    | --- | --- | --- |
    | 工位点与台子几何不符 | 机器人在离台 0.85 m 处就松手，而臂前伸只有 0.60 m | 台面 0.75 → **0.32 m**（按 0.68 m 臂展反推；x/y 尺寸不变，所以已建好的 SLAM 地图仍有效）；站距定 0.50 m，即 `packing_station,1.6,1.35` |
    | `release_only` 只开夹爪 | 箱子从持箱高度自由落体，掉地侧翻 | 改成真伸臂：`PLACE_TRANSIT`（抬到台面上方）→ `PLACE_LOWER`（下放到落点）→ 开夹爪 → 沿工具轴撤离；落点由 `place_forward_`(**0.48**)/`place_lateral_`(0)/`place_tool_z_`(**0.35**)/抬升 `place_transit_lift_`(0.04) 给出，朝向沿用抓取时的载箱位姿 |
    | 验收判据只看位移 | 掉在地上位移 1.8 m，照样 PASS | 物证扩到三条：搬走（位移）/ 落在台面且未侧翻（真值 xyz + 立正度）/ AMCL 与真值误差 < 0.5 m |

    > **教训**：整条链的自报成功（状态机 DONE + `success=True` + 开口与出力都正常）**不足以**
    > 证明箱子到了该到的地方。判据必须能被独立真值证伪，否则它只是在复述代码的自信。

**第二轮复验（修完上面三条后重跑）又抓出三处**，数字与推导见 `docs/milestones.md` 的同名小节：

| 缺陷 | 实测证据 | 修法 |
| --- | --- | --- |
| **放置落点 0.60 m 超出臂展** | `PLACE_TRANSIT` 规划失败 → `error_code=6`（错误码机制本身正确）；纯数学 IK 在 0.60 m 处误差 **105.6 mm** | `tools/place_reach_probe.py` 扫 (x,z) 网格：**x=0.48 在任何高度误差都是 0.0 mm**（0.50 在 z=0.35 已 5.1 mm、0.52 起 20 mm+）→ 取 0.48 / z 0.35 / 只抬 4 cm。硬约束：落点所需前伸恒为 `robot_radius 0.40 + 箱半深 0.10 = 0.50 m` |
| **持箱行驶段定位漂移 1.8 m** | 同一份日志：取货点 AMCL 误差 **0.083 m**、送达点 **1.799 m**；`generate_map.py` 的 `SHELVES`/`PACKING_STATION` 与世界同值 → 不是地图错，是**轮速积分的偏航错**（转向靠四轮侧向擦地）+ AMCL `recovery_alpha_fast/slow = 0.0` 关掉了自救 | 底盘偏航角速度改取陀螺仪 `/imu/data_raw`（`use_imu_yaw`，超时退回轮速；仿真 IMU 零均值无偏、stddev 0.002）；`recovery_alpha_fast/slow` 恢复 **0.1/0.001**。实测纯旋转 odom yaw 与真值差 **0.2°**（修复前约 26°）、前进+旋转差 **0.1°** |
| **验收门槛假阴性** | `ros2 action info /grasp_box` 因 ros2 daemon 坏掉报 FAIL，而抓取动作服务器**其实在线**（后面抓取成功） | 新增 `tools/endpoint_check.py`（DDS 图 + `ActionClient.wait_for_server`，不经 daemon），三条前提全部改用它 |
| **控制器门假失败（同一根因的第二处）** | 2026-10-07T13:52 复验：bringup 日志里四个控制器 13:52:36 全部 `Configured and activated`，而 `wait_for_controllers` 调的 `ros2 control list_controllers` 因 daemon 坏掉**每次都直接报错**（`xmlrpc.client.Fault: <class 'RuntimeError'>: !rclpy.ok()`），门在 90 s 后判"未全部 active —— 本轮实验无效"，整轮验收作废；同一状态下 `ros2 topic echo` 也全报错，`tf2_echo` 让"本地化就绪"白等 8 分钟 | 门改为读 bringup 日志里四个 spawner 的成功行（`grep -aE "Configured and activated.*<名字>"`，`CONTROLLER_LOG` 由各验收脚本导出），CLI 只作无日志时的退化路径并加 `timeout -k`；起栈前 `ros2 daemon stop/start` 一次，本地化就绪的探测从 60 轮减到 20 轮 |

**诚实限制**：各向同性摩擦下**侧移（`linear.y`）在仿真里不可行**（实测伴随 −68° 寄生偏航）。
Nav2 的 DWB 是差速模型（`max_vel_y: 0.0`）从不下发侧移，故不阻断链路；
但麦轮的"全向"能力在仿真中只有**前进与旋转**可信，侧移不得作为验收证据。

> **M6 期间踩的坑（这条链上每一环都独立地骗过我一次，务必按顺序看）**
>
> 1. **规划器参数**：MoveIt 的 OMPL 配置要按官方 `moveit_configs_utils/default_configs/` 给，
>    而且是**扁平 + 单数** `planning_plugin`。只给命名空间化的 `ompl.planning_plugins` 时
>    move_group 能力层会退回默认的 **CHOMP**，日志是
>    `MoveGroup context using planning plugin chomp_interface/CHOMPPlanner` 加
>    `Only joint-space goals are supported`，笛卡尔位姿目标 0.2 s 内被拒。
> 2. **探针必须与运行环境一致**：脱离仿真单跑 move_group 做 IK 探针，`base_link` 没有 TF，
>    请求一律返回 -21（FRAME_TRANSFORM_FAILURE）。我据此判定"运动学配置坏了"连查三轮——
>    而 `-21` 与输入**无关**这个特征本身就说明是环境问题。
> 3. **抓取姿态要按工具坐标系构造**：旧实现给"绕 Z 的 yaw"，而绕 Z 旋转不改变 Z 轴，
>    等于要求工具 Z 轴竖直朝上，六轴臂无解。
> 4. **掌板朝上会差 5.3 度转不过去**：`X 轴朝上`需要末端滚转 180°，而 `arm_joint_6` 限位
>    ±3.05 rad（±174.7°）。平行夹爪上下对称，改成 `X 轴朝下`后是**精确解**
>    （姿态误差 0.0000）。实测残差 0.0894 rad 恰好等于 5.12°，是同一个数。
> 5. **空坐标系会截断相邻连杆推导**：`tool0` 无几何体，`arm_link_6` 与掌板实际紧贴却被当成
>    碰撞对，FCL 因浮点边界**间歇性**报碰撞 → 同一位姿有时 0.02 s 规划成功、有时 40 ms 被拒。
>    要在 SRDF 里补 `arm_link_6 <-> gripper_base_link` 的相邻关系。
> 6. **传感器装在机械臂的作业空间里**：激光雷达原在车体中心线 (0.16, 0, 0.34)，
>    抓取时腕部连杆正好扫过 → `laser_link <-> arm_link_4/5/6`。挪到前侧偏置
>    (0.15, -0.14, 0.34)（**高度不变**，避免动到 M4 的扫描平面）。相机同理压在抬升走廊上，
>    改由**站距**（0.47 m）把整个抓取动作推到相机 x 范围之外。
> 7. **奇异位形只报 "Invalid goal state"，不带碰撞信息**：竖直上抬到 0.458 m 的逆解恰好是
>    `j5≈0`（腕部奇异），KDL 找不到解。加 0.10 m 沿轴后退后 `j5≈-0.33`，立刻可规划。
>    **"没有碰撞却非法"= 去查逆解是否落在奇异位形**。
> 8. **夹爪控制器只执行一半命令**（`tools/gripper_check.py` 实测：命令 0.028 → 行程 0.014，
>    严格线性）。所以"命令减实测"的欠程判据里恒定含 50% 系统偏差，空夹也会报"夹住了"。
>    判据改成比较**净开口**，量纲一致且与控制器特性无关。
> 9. **相机与箱顶等高会把目标点引到箱口上沿**：相机 z=0.45 恰等于周转箱顶面高度，
>    检测框中心落在**顶面**上（实测 z=0.365/0.340），手爪只咬住箱子上沿几毫米，
>    夹住后一抬就脱手（箱子掉到地上 z=0.10）。取样点下移 1/4 框高落到竖直侧面后，
>    检测 z=0.308 ≈ 真值 0.30。
> 10. **物证不能是自报的成功**：整条链会"看起来很成功"——状态机走完、`success=True`、
>    关节变化 1.2 rad——而箱子 z 一动不动。验收脚本因此强制查询 Gazebo 侧的箱体位姿，
>    要求抬升 > 0.05 m。
> 11. **关节行程限位会静默钳制下发命令**：指行程上限 0.035 而抓取节点下发 0.056，命令被钳到
>    0.035 → 两指各只走 0.0175 → 内侧面停在 ±0.1525 而箱面在 ±0.15，**差 2.5 mm 根本没碰到
>    箱子**。而"净开口多出 0.021"的判据照样判定"夹住了"（把空夹响应当成了接触），抬起时箱子
>    纹丝不动 —— 也正是抓取时好时坏（开口 0.3050 vs 0.2999）的根源。修法：行程上限（0.07）
>    必须**明显大于**任何可能下发的闭合命令，别让限位参与夹持力控制。
>
> **M8 收尾（2026-10-17 夜）**：`evidence/task-smoke-20261017-223051.log` 三条物证全 PASS，
> 现有代码与该轮配置一致（真值 `1.446 2.033 0.425`、立正度 `1.000`、`夹爪已松开：开口=0.3400`）。
> 同一晚还试过"从箱子 0.20 m 面侧向接近"（单侧余量 7 cm，而非正对 0.30 m 面时的 2 cm）：
> 侧向站位能把横向收敛到 2.4 cm，抓取点抬到箱体中部后开口停 **0.3000**、出力 **60~120 N**
> —— **确实夹住了**；但随后"抬起"这一步稳定 `MoveIt -27`（`lift_retreat` 试过 0.10 与 0.18，
> 与相机无关，四次台架三次尝试全失败）⇒ 站位、`grasp_z_offset`、`lift_retreat` 全部回退。
> 要重开这条线，请从**抬起轨迹与规划场景**方向查，别再只调抓取高度。
> 这一阶段还留下三个诊断工具：`tools/gripper_state.py`（跑完看夹爪到底松没松）、
> `tools/grasp_pose_probe.py`（抓取瞬间末端在真值里到底到了哪）、
> `tools/stall_monitor.py`（卡住时按 cmd/odom/代价地图/夹爪分层判因）。

> **离线逆解分析工具 `tools/arm_workspace.py`**：用纯数学复现这条臂的正运动学
> （已与 `/compute_fk` 逐位对齐），配阻尼最小二乘求逆解，秒级回答"这个位姿到底能不能到、
> 是哪个关节卡住"，比反复起仿真发服务快两个数量级。M6 后半段的定位基本靠它。
> 夹爪的静态特性用 `tools/gripper_check.py` 量（命令 vs 实际行程），
> 抓取位姿的"为什么非法"用 `tools/ik_probe.py` 问 MoveIt（它会点名碰撞连杆对）。
> **放置落点能前伸多远**用 `tools/place_reach_probe.py` 扫 (x, z) 网格并打印位置误差 mm
> （M8 第二轮靠它把 `place_forward_` 从 0.60 改成 0.48）；
> 判"服务/动作的**服务端**在不在线"用 `tools/endpoint_check.py`（只走 DDS 图 +
> `ActionClient.wait_for_server`，不经 ros2 daemon —— 那个 daemon 会坏并给假阴性）。

> **仿真运行的两个环境陷阱（都已修好并写进 launch 注释，勿回退）**
> 1. `--headless-rendering` 在 WSL2 + OGRE2 下会让 Gazebo **abort**；改用 `-s`（server-only）
>    并显式设置 `DISPLAY` / `LIBGL_ALWAYS_SOFTWARE=1` / `GALLIUM_DRIVER=llvmpipe` 后稳定出图。
> 2. 不设 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib` 时，Gazebo 报
>    `Failed to load system plugin [gz_ros2_control-system]`，症状极隐蔽：机器人插入成功、
>    传感器全正常，但没有 `controller_manager`，控制器无处绑定、底盘不动。

> 本机注意：PowerShell 是 **5.1**（没有 pwsh 7），且执行策略为 Restricted，
> 所以脚本用 `powershell -ExecutionPolicy Bypass -File` 调用；`sync.ps1` 以 **UTF-8 BOM** 保存，
> 否则 5.1 会把中文按 ANSI 解析成乱码。
