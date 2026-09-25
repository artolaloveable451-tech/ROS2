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

详见 [`docs/milestones.md`](docs/milestones.md)。当前进度：**M0–M6 全部完成并验收通过**（下一步 M7 异常容错，按用户要求暂停）。
限速已实测：导航全程 396 条采样，峰值 **0.500 m/s**，符合 PDF §4 的 0.5 m/s 要求。
抓取已实测：周转箱被**真实抬离台面 0.079 m**（世界 z 0.375 → 0.454），不是"动作自报成功"。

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
地图由 `tools/generate_map.py` 按 world 几何程序化生成（200×120 px @0.05 m/px）；
Nav2 参数从官方默认派生（见 `config/nav2_params.README.md` 的改动明细）。

M0 证据：`evidence/evidence-20260924-211212.txt`（8 包构建/测试全绿，4 个接口注册）。
M1 证据：`evidence/evidence-20260924-212514.txt`（构建 + 5 个自定义接口 + 39 项测试全绿）、
`evidence/smoke-20260924-212756.log`（运行期：节点/话题/三条 TF 链全部连通）。
M2 证据：`evidence/evidence-20260924-214227.txt`（构建 + 75 项测试全绿，含 pty 真串口路径）、
`evidence/smoke-20260924-214324.log`（运行期：IMU 100 Hz、accel.z≈9.8、四元数范数 1.0、诊断正常）。
M3 证据：`evidence/evidence-20260924-222251.txt`（构建 + 81 项测试全绿）、
`evidence/sim-smoke-20260924-222349.log`（仿真运行期 15/15 全通：`/clock` 32.7 Hz、`/scan` 9.4 Hz、
`/imu/data_raw` 226 Hz、`/joint_states` 76.8 Hz、相机 11.9 Hz、深度 10.9 Hz；`/cmd_vel` 0.3 m/s
持续 3 s 使 `/odom` 的 x 从 0 增至 **1.20 m**，四轮关节速度非零）。
M6 证据：`evidence/grasp-smoke-20260925-231604.log`（`GraspBox` 一次成功：
状态机 `OPEN_GRIPPER→PRE_GRASP→APPROACH→CLOSE→VERIFY_GRIP→LIFT→DONE`，
闭合判定实测开口 **0.2999 m** ≈ 箱宽 0.30（接触确认），抬起后开口 0.3001（箱子仍在指间），
**周转箱世界 z 0.375 → 0.454，被抬离台面 0.079 m**）。

> ### M6 期间踩的坑（这条链上每一环都独立地骗过我一次，务必按顺序看）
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
>
> **离线逆解分析工具 `tools/arm_workspace.py`**：用纯数学复现这条臂的正运动学
> （已与 `/compute_fk` 逐位对齐），配阻尼最小二乘求逆解，秒级回答"这个位姿到底能不能到、
> 是哪个关节卡住"，比反复起仿真发服务快两个数量级。M6 后半段的定位基本靠它。

> **仿真运行的两个环境陷阱（都已修好并写进 launch 注释，勿回退）**
> 1. `--headless-rendering` 在 WSL2 + OGRE2 下会让 Gazebo **abort**；改用 `-s`（server-only）
>    并显式设置 `DISPLAY` / `LIBGL_ALWAYS_SOFTWARE=1` / `GALLIUM_DRIVER=llvmpipe` 后稳定出图。
> 2. 不设 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib` 时，Gazebo 报
>    `Failed to load system plugin [gz_ros2_control-system]`，症状极隐蔽：机器人插入成功、
>    传感器全正常，但没有 `controller_manager`，控制器无处绑定、底盘不动。

> 本机注意：PowerShell 是 **5.1**（没有 pwsh 7），且执行策略为 Restricted，
> 所以脚本用 `powershell -ExecutionPolicy Bypass -File` 调用；`sync.ps1` 以 **UTF-8 BOM** 保存，
> 否则 5.1 会把中文按 ANSI 解析成乱码。
