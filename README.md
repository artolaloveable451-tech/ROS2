# warehouse_robot — ROS 2 Humble 仓储具身智能机器人

麦轮底盘 AGV + 6 轴机械臂 + RGB-D 相机的仓储机器人仿真工程：在 Gazebo Fortress 里完成
**「识别货架周转箱 → 对准 → 抓取 → 搬运 → 放置到打包台 → 松爪撤离」** 的业务闭环，
全程由一条 WMS 指令驱动，结果用 Gazebo 真值（而不是机器人自报的状态）验收。

> 说明：本仓库是仿真工程。真机 USB 串口 IMU / 相机在 WSL2 内不可直接用，
> 因此硬件接口按真机语义实现，另附 mock 驱动与回放数据，替换驱动即可上真机。

## 业务链路

```
WMS 指令 (/wms/submit_task: source_shelf, dest_station, box_label)
        │
        ▼
task_manager ── NAV_TO_SHELF ──► Nav2 NavigateToPose（A3 货架前 0.47 m）
        │        ALIGNING     ──► 视觉伺服：摆正车体 + 收敛到标准站距与横向
        │        GRASPING     ──► 感知 /perception/detect_object → C++ Action /grasp_box
        │        NAV_TO_STATION──► Nav2 导航到打包台（限速 0.25 m/s）
        │        PLACING      ──► 沿工具轴转场 → 下放到台面上方 → 开爪 → 撤离
        ▼        DONE
     结果回执 + 事件话题
```

状态机：`IDLE → NAV_TO_SHELF → ALIGNING → GRASPING → NAV_TO_STATION → PLACING → DONE`，
任一段失败进入 `FAILED` 并回传 `error_code`（0 成功 / 1 导航 / 2 规划 / 3 抓取 / 4 放置 /
5 感知 / 6 碰撞风险 / 8 硬件）。

## 验收：四条物证

自报成功不算数，用独立真值判定（`tools/wsl_task_smoke.sh` 自动核算）：

| 物证 | 判据 | 数据来源 |
| --- | --- | --- |
| 一 位移 | 箱子位移 > 0.5 m | `ign topic -e -t /world/warehouse/pose/info` |
| 二 落位 | 箱子在台面 x 1.0~2.2 / y 1.8~2.6 / z 0.33~0.55，且立正度 > 0.7 | 同上 |
| 三 定位 | AMCL 与真值 xy 误差 < 0.5 m | `/amcl_pose` vs Gazebo 真值 |
| 四 松爪 | 任务结束时夹爪开口 ≥ 0.30 m（排除"举着箱子站在台边"） | `/joint_states` |

最近一次全过：`evidence/task-smoke-20261017-223051.log`（真值 `1.446 2.033 0.425`、
立正度 `1.000`、夹爪开口 `0.3400`）。

## 包结构（8 个包，依赖单向向下）

```
src/
├── warehouse_msgs/          # 接口契约：Action / Service / Message
├── warehouse_description/   # URDF/Xacro、SRDF、mesh
├── warehouse_gazebo/        # world、货架/托盘/周转箱模型、麦轮运动学、ros_gz 桥
├── warehouse_bringup/       # 顶层 launch、Nav2 参数、地图、底盘驱动、TF
├── warehouse_imu/           # 串口 IMU 节点 + mock 驱动
├── warehouse_perception/    # 颜色检测 + 深度反投影（RGB-D → base_link 位姿）
├── warehouse_manipulation/  # C++ MoveIt2 抓取 Action Server（含放置、打滑监测）
└── warehouse_task_manager/  # 任务编排状态机、视觉伺服对准、WMS 服务
```

## 快速开始

### 1. 环境

Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress + MoveIt 2.5 + Nav2 1.1（实测组合见
`docs/handover.md` 第 1 节）。依赖安装：

```bash
sudo apt install -y ros-humble-desktop ros-humble-ros-gz ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-moveit ros-humble-xacro ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-gz-ros2-control ros-humble-controller-manager \
  ros-humble-tf2-tools python3-numpy python3-opencv
```

### 2. 构建

```bash
bash tools/wsl_build.sh        # 清空 build/install/log 做全量重建 + colcon test + xacro 校验
```

通过时打印 `结果: PASS (build=0 test=0 test-result=0 missing_pkgs=0)`，
并把完整日志写到 `evidence/evidence-<时间戳>.txt`。

### 3. 跑一次端到端验收（无界面，约 4~6 分钟）

```bash
bash tools/wsl_m8_smoke_monitored.sh      # = 验收脚本 + 每秒状态监视器
```

结论行形如 `结果: PASS   (一条 WMS 指令端到端完成，且箱子真的到了工位)`。

### 4. 跑带界面的演示（WSLg，需要 `/mnt/wslg` 可用）

```bash
bash tools/wsl_gui_demo.sh      # Gazebo 窗口常驻，跑完不自动收摊
bash tools/wsl_stop_sim.sh      # 收摊（含清 /dev/shm/fastrtps_*）
```

### 5. 分级验证（出问题时按此逐级定位，别一上来就跑全链路）

| 命令 | 覆盖范围 | 耗时 |
| --- | --- | --- |
| `bash tools/wsl_build.sh` | 编译 + 单测 + xacro + 包可见性 | ~2 min |
| `bash tools/wsl_sim_smoke.sh` | Gazebo + 桥 + 控制器 + TF | ~1 min |
| `bash tools/wsl_nav_smoke.sh` | 定位 + 导航到目标点 | ~3 min |
| `bash tools/wsl_grasp_smoke.sh` | 感知 + MoveIt 抓取（不走导航） | ~3 min |
| `bash tools/wsl_fault_smoke.sh` | 异常注入与容错（超时、丢目标、打滑） | ~4 min |
| `bash tools/wsl_task_smoke.sh` | 全链路 + 四条物证 | ~6 min |
| `bash tools/wsl_motion_probe.sh` | 底盘前进/旋转/侧移逐项对照真值 | ~2 min |
| `bash tools/wsl_gripper_probe.sh` | 夹爪两指分别下命令，定位单指不响应 | ~2 min |

## 工具链（`tools/`）

| 脚本 | 作用 |
| --- | --- |
| `sync.ps1` | Windows 镜像 ↔ WSL 工作区同步（`up` / `down` / `build` / `git`） |
| `style_check.ps1` | 风格预检：行长 ≤ 99、D213 docstring、行尾/编码/Tab |
| `wsl_build.sh` | 全量构建 + colcon test + 证据落盘 |
| `wsl_*.sh` | 分级验收脚本（见上表） |
| `lib_ros_checks.sh` | 就绪门：控制器（读 spawner 日志）、真实订阅者探针、残留仿真清理 |
| `endpoint_check.py` | 不依赖 ros2 daemon 检查服务/动作是否在线 |
| `stall_monitor.py` | 每秒打印 cmd/odom/amcl/四轮/夹爪/近身致命格，定位卡死环节 |
| `grasp_pose_probe.py` | 抓取瞬间末端与箱子的真值位置、夹爪开口/出力 |
| `place_reach_probe.py` | 放置点可达性网格（臂展边界实测） |
| `gripper_check.py` / `gripper_state.py` / `gripper_probe.py` | 夹爪静态特性、任务后是否松开、两指分别诊断 |

## 已知限制

1. **侧移不可用**：仿真轮是光圆柱（Fortress/DART 不支持 `fdir1` 方向摩擦），`linear.y` 不产生位移；
   Nav2 用差速模型（`max_vel_y: 0`），不影响导航，但"横向微调"只能靠转向。
2. **原地旋转效率低**：实测约 0.07~0.11 rad/s（命令 0.3 rad/s），靠轮胎擦地实现。
3. **导航精度 ~7~9 cm**：`xy_goal_tolerance` 收到 0.05 会让第一段导航 180 s 都不收敛，已回退 0.10；
   最后 0.2 m 由 `_creep_to_table` 底盘爬行补齐。
4. **夹爪静摩擦死区**：组合命令 0.028 m 时右指可能一动不动（单指命令能带动）。已加启动预热
   （组合压 → 单指点动补救 → 组合复验）+ 状态新鲜度守卫；运行中途掉线仍靠外层重试。
   预热/点动用独立短超时（`warmup_timeout_s`，默认 2.5 s），整个抓取动作有总预算（`grasp_budget_s`，
   默认 120 s）保证故障有界返回；空夹零行程且无接触力归为 `GRIP_SLIP(3)` 而不是硬件故障。
5. **抓取裕度小**：箱宽 0.30 m、开口 0.34 m，单侧仅 20 mm；横向偏差必须 < 20 mm，
   这也是 `align_lateral_tolerance_m = 0.015` 的由来。接近段用 `computeCartesianPath` 直线规划，
   且必须显式 `setPoseReferenceFrame(base_link)` —— 它不读 PoseStamped 的 frame，默认参考系
   `base_footprint` 比 `base_link` 低 0.075 m，不显式指认会让指爪切进箱子下半部。
6. **六轴全零位奇异**：HOME 姿态用非零位姿规避。
7. **单实例**：同机只能跑一套 Nav2/仿真，残留进程会导致 `TF_OLD_DATA`。

## 文档索引

| 文档 | 内容 |
| --- | --- |
| `docs/handover.md` | 交接：环境实测、命令总表、已知限制、里程碑细节、开放项 |
| `docs/milestones.md` | M0–M8 每阶段验收与缺陷复盘 |
| `docs/architecture.md` | 节点/话题/服务/动作拓扑与数据流 |
| `docs/dev-notes.md` | 开发期逐条踩坑记录（原 README，保留作历史） |

## 许可

本项目以 **Apache License 2.0** 开源，全文见仓库根目录的 [LICENSE](LICENSE)。
你可以自由使用、修改、分发与商用，但需保留版权与许可声明，并附上许可证副本；
若原项目提供了专利授权，该授权同样适用于你的使用。
