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
```

**约定**：不要在 WSL 里手工修改 `src/warehouse_robot` 下的源文件——`up` 带 `--delete`，
WSL 侧改动会被覆盖。要改就先 `down` 回传，或在镜像侧改。

## 验收纪律

每个里程碑必须给出「命令 / 期望输出 / 实际输出」三段证据，`colcon build` 与 `colcon test`
全绿才算通过，通过后才进入下一个里程碑。证据落在 `~/ros2_ws/evidence/`（构建后由 `down` 回传）。

## 里程碑

详见 [`docs/milestones.md`](docs/milestones.md)。当前进度：**M0 基建**。
