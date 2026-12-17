# 架构与通信拓扑（权威契约）

本文是**接口与拓扑的唯一权威定义**。代码与本文不一致时，先改本文再改代码——不允许"代码里悄悄多一个话题"。

对应 PDF：§2（架构与环境）、§3（IMU）、§4（Nav2）、§5（仿真）、§6（视觉）、§7（抓取）、§8（容错）、§9（调度）。

---

## 1. 分层与依赖方向

```
        ┌──────────────────────────────────────────────┐
        │ warehouse_task_manager   （编排 / 业务闭环）  │  §9
        └───────────┬──────────────────────┬───────────┘
                    │ Action               │ Action
        ┌───────────▼──────────┐  ┌────────▼─────────────┐
        │ warehouse_manipulation│  │ Nav2 (nav2_bringup)  │  §7/§8 · §4
        │ grasp_action_server   │  └────────┬─────────────┘
        └───────────┬──────────┘           │ /cmd_vel
                    │ BoxDetection          │
        ┌───────────▼──────────┐  ┌─────────▼────────────┐
        │ warehouse_perception │  │ 底盘抽象（基地驱动）  │  §6 · §5
        └───────────┬──────────┘  └─────────┬────────────┘
                    │                        │
        ┌───────────▼────────────────────────▼────────────┐
        │ warehouse_description（URDF/TF）· warehouse_msgs │  §5 · 契约
        └──────────────────────┬──────────────────────────┘
                               │
        ┌──────────────────────▼──────────────────────────┐
        │ warehouse_gazebo（仿真）/ 真机驱动（同一接口）    │  §5
        └─────────────────────────────────────────────────┘
```

**硬约束**

1. 依赖只能向下：上层可以依赖下层，下层**不得**反向依赖上层。
2. `warehouse_bringup` 只做组合与参数，不写业务逻辑；**唯一例外**是底盘抽象层（见 §7 的待定项 D1）。
3. 所有跨节点数据必须用 `warehouse_msgs` 里的接口，或 ROS 标准消息；禁止自定义"影子消息"。
4. 仿真与真机共用同一套上层逻辑，切换只发生在**驱动层**（`warehouse_gazebo` ↔ 真机驱动），靠 launch 参数与 `ros2_control` 硬件插件选择，不在业务代码里 `if is_simulation`。

---

## 2. 节点清单

| 节点 | 包 | 语言 | 职责 | 引入里程碑 |
| --- | --- | --- | --- | --- |
| `robot_state_publisher` | warehouse_description | C++（官方） | URDF → TF 树 | M1 |
| `imu_node` | warehouse_imu | Python | 串口/仿真 IMU → `sensor_msgs/Imu`，含协方差、时间戳、自检与重连 | M2 |
| `wheel_kinematics` | 底盘抽象 | Python | 麦轮逆运动学 `/cmd_vel` → 四轮速度；正运动学 → 轮式里程计 | M3 |
| `ekf_node`（robot_localization） | warehouse_bringup | C++（官方） | `/odom`(轮式) + `/imu/data` → `/odometry/filtered` 与 `odom→base_footprint` | M3 |
| `ros_gz_bridge` | warehouse_gazebo | C++（官方） | Gazebo ↔ ROS 话题桥接（仅仿真） | M3 |
| `controller_manager` + `gz_ros2_control` | warehouse_gazebo | C++ | 四轮与机械臂关节控制（仅仿真） | M3 |
| Nav2 栈（`map_server`/`amcl`/`planner_server`/`controller_server`/`bt_navigator`/`behavior_server`） | nav2_bringup | C++（官方） | 已知地图自主导航 | M4 |
| `object_perception_node` | warehouse_perception | Python | RGB-D → 目标 3D 位姿 | M5 |
| `move_group` | moveit | C++（官方） | 运动规划与碰撞检查 | M6 |
| `grasp_action_server` | warehouse_manipulation | **C++** | `GraspBox` Action：规划 → 抓取 → 放置，带状态机与容错 | M6/M7 |
| `task_manager_node` | warehouse_task_manager | Python | WMS 指令 → 编排导航与抓取 | M8 |

> 语言决策依据：Humble 的 apt 源里没有 `ros-humble-moveit-py`（已实测 `NOT_IN_INDEX`），
> 故抓取节点走 C++ `MoveGroupInterface`。

---

## 3. 话题（Topic）契约

QoS 约定：`S` = `rclcpp::SensorDataQoS`（BEST_EFFORT，深度 5）；`R` = RELIABLE（默认）；
`T` = TRANSIENT_LOCAL（latched）。

| 话题 | 类型 | 发布者 → 订阅者 | QoS | 说明 |
| --- | --- | --- | --- | --- |
| `/robot_description` | `std_msgs/String` | robot_state_publisher → rviz/move_group | T | URDF 全文 |
| `/joint_states` | `sensor_msgs/JointState` | 仿真控制器 / 真机驱动 → robot_state_publisher | R | 关节位置（M3 起有非固定关节） |
| `/imu/data_raw` | `sensor_msgs/Imu` | imu_node → ekf | S | 原始 IMU（已带标定后的协方差） |
| `/imu/data` | `sensor_msgs/Imu` | imu_node → ekf/上层 | S | 设备端解算的姿态（四元数）+ 角速度 + 加速度；姿态无效时 `orientation_covariance[0] = -1` |
| `/wheel_states` | `sensor_msgs/JointState` | 仿真控制器 / 真机驱动 → wheel_kinematics | R | 四轮角度与角速度 |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 / teleop → wheel_kinematics | R | 车体速度指令（麦轮含 y 分量） |
| `/wheel_velocity_cmd` | `std_msgs/Float64MultiArray` | wheel_kinematics → ros2_control | R | 四轮目标角速度（仿真与真机同一接口） |
| `/odom` | `nav_msgs/Odometry` | wheel_kinematics → ekf | R | 轮式里程计（含协方差，必须给对否则 EKF 会漂） |
| `/odometry/filtered` | `nav_msgs/Odometry` | ekf → Nav2 | R | 融合后里程计 |
| `/scan` | `sensor_msgs/LaserScan` | 仿真雷达 / 真机雷达 → Nav2 | S | 2D 激光（Nav2 costmap 输入） |
| `/camera/color/image_raw` | `sensor_msgs/Image` | 相机 / 桥接 → perception | S | RGB |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | 相机 / 桥接 → perception | S | 深度（对齐到彩色帧） |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 相机 / 桥接 → perception | S | 内参 |
| `/perception/detections` | `warehouse_msgs/BoxDetection` | perception → task_manager、rviz | R | 检测连续流（抓取前查询用服务） |
| `/perception/markers` | `visualization_msgs/MarkerArray` | perception → rviz | R | 可视化：框、位姿轴、文本 |
| `/gripper_controller/commands` | `std_msgs/Float64MultiArray` | manipulation → ros2_control | R | 夹爪左右指位置指令（顺序：左指、右指） |
| `/joint_states`（夹爪） | `sensor_msgs/JointState` | ros2_control → manipulation | R | 夹爪位置/速度/力矩反馈（§8 判打滑与卡阻数据源） |
| `/task_manager/state` | `warehouse_msgs/TaskState` | task_manager → 上位机/监控 | R | 任务状态机对外状态 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 各节点 → 监控 | R | 自检与故障上报（M2 起 imu_node 已发布：链路、帧计数、校验和错误、重连次数、帧龄；M7 扩展） |
| `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | 见 §5 | `/tf` R；`/tf_static` T | 坐标变换 |

**命名约定**：话题一律小写下划线；节点内私有参数用 `~/`；不使用全局命名空间污染（如 `/data`）。

**IMU 串口协议（M2 定稿）**：默认使用自定义二进制帧 `WAREHOUSE_IMU_V1`——`0xAA55` 帧头 +
负载长度 + 消息类型 + 校验和，22 字节负载（加速度 int16×3、角速度 int16×3、四元数 int16×4、
温度 int16，全部小端）。量程 LSB 与协方差全部走参数（`warehouse_imu/config/imu.yaml`），
**解析器可整体替换**：换硬件只改解析器与参数，节点与上层逻辑不动。
格式细节见 `warehouse_imu/imu_protocol.py` 顶部注释。

**时间戳策略（M2 定稿）**：默认 `timestamp_source: monotonic` —— 把时间锚定在启动瞬间的挂钟时间，
再用单调时钟推进。原因是实测到一个真实缺陷：WSL2 上系统时钟会向后跳
（301 帧里出现 1 次 **-1.1268 s**），而"回退就 +1ns"的常规兜底会让时间戳实际冻住一秒多，更糟。
`use_sim_time=true` 时节点自动切到 ROS 时钟（仿真时间必须来自 `/clock`）。
诊断里的 `clock_skew_ms` 用于观测这一偏差。

---

## 4. 服务与 Action 契约

| 接口 | 类型 | 服务端 ← 客户端 | 说明 |
| --- | --- | --- | --- |
| `/perception/detect_object` | `warehouse_msgs/srv/DetectObject` | perception ← task_manager / manipulation | "要一次准结果"的同步查询；支持 ROI 与置信度阈值 |
| `/wms/submit_task` | `warehouse_msgs/srv/SubmitTask` | task_manager ← WMS 网关 | WMS 下发指令（FETCH/CANCEL/STATUS），返回 `task_id` |
| `/grasp_box` | `warehouse_msgs/action/GraspBox` | manipulation ← task_manager | 抓取并放置；`dry_run` 用于安全联调 |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 ← task_manager | 导航到点（官方接口，不自造） |

**为什么检测既有话题又有服务**：话题用于连续流与可视化（调试友好），服务用于抓取前的确定性查询
（避免"拿着两帧前的位姿去抓"）。两者共用同一套内部检测管线，不允许两套实现。

---

## 5. TF 树（坐标变换）契约

```
map                          ← AMCL 发布（M4）
 └─ odom                     ← ekf_node 发布（M3）
     └─ base_footprint       ← ekf_node 发布（M3）
         └─ base_link        ← robot_state_publisher（URDF，M1 起）
             ├─ imu_link                     （固定，M1）
             ├─ camera_link                  （固定，M1）
             │   └─ camera_optical_frame     （固定，M1；相机坐标系 z 向前）
             ├─ arm_base_link                （固定，M1）
             │   └─ … 6 轴链 … → tool0       （M3/M6 展开）
             ├─ wheel_fl_link / wheel_fr_link / wheel_rl_link / wheel_rr_link  （M3）
             └─ laser_link                   （M3）
```

**规则**

1. `base_link` 是车体几何中心，`base_footprint` 是其在地面的投影（导航唯一基准）。
2. **位姿一律在 `base_link` 下表达**（`BoxDetection.pose.frame_id` 固定为 `base_link`），
   相机系 → 基坐标系的变换由感知节点内部用 TF 完成，下游不需要知道相机装在哪。
3. `camera_optical_frame` 遵守光学约定（x 右、y 下、z 前）；`camera_link` 遵守机体约定（x 前、y 左、z 上）。
4. 只有 `robot_state_publisher` 可以发布车体内部的静态/关节变换；导航层只发布 `map→odom→base_footprint`。
5. 任何"多父"帧都是错误：每个 frame 只能有一个父。
6. **`BoxDetection.pose` 的语义是"可见表面中心 + 抓取接近方向"，不是箱子几何中心。**
   位置 = ROI 中心像素按该处深度反投影得到的**近端面中心**；姿态的 **Z 轴** = 从基座指向目标的
   水平接近方向（夹爪手指沿工具 +Z 伸出，所以 Z 就是伸入方向），X 轴竖直（掌板成竖墙），
   Y 轴 = Z×X 即两指张开方向。抓取节点沿 −Z 退 `tool_stand_off` 得到工具目标位姿。
   > 这里踩过坑：早期姿态只给"绕 Z 的 yaw"。绕 Z 旋转**不改变 Z 轴本身**，等价于要求工具 Z 轴
   > 竖直朝上（口朝天）去够前方 0.3 m 高处的箱子，六轴臂无解，规划器报 `Invalid goal state`。
   > 姿态必须按工具坐标系的物理含义构造，不能用"朝向目标的平面角"想当然。

---

## 6. 关键时序

### 6.1 抓取（§7/§8）

```
task_manager            manipulation            perception          Nav2
     │                        │                      │                │
     │ NavigateToPose(A3 前) ─┼──────────────────────┼───────────────►│
     │◄───────────────────────┼──────────────────────┼──── result ────│
     │ GraspBox(box_id, ─────►│                      │                │
     │  place_target)         │ DetectObject(ROI) ──►│                │
     │                        │◄── BoxDetection ─────│                │
     │                        │ 预抓取→接近→闭合      │                │
     │                        │ (读 /gripper/state)   │                │
     │◄── feedback(state) ────│                      │                │
     │                        │ 判打滑 → 视觉重定位 ─►│ (M7)           │
     │◄── result(success, ────│                      │                │
     │      error_code)       │                      │                │
```

### 6.2 任务状态机（§9，权威定义见 `TaskState.msg`）

```
IDLE → ACCEPTED → NAV_TO_SHELF → SEARCHING → ALIGNING → GRASPING
     → NAV_TO_STATION → PLACING → DONE
任一步失败 → FAILED(error_code)；收到 CANCEL → CANCELLED
```

---

## 7. 参数与配置来源

| 配置 | 文件 | 说明 |
| --- | --- | --- |
| 车体几何与帧偏移 | `warehouse_description/urdf/*.xacro`（properties 段） | **单一真源**：Nav2 footprint、相机安装位、仿真模型都从这里取 |
| Nav2 参数 | `warehouse_bringup/config/nav2_params.yaml` | M4 |
| EKF 参数 | `warehouse_bringup/config/ekf.yaml` | M3 |
| 仿真 world 与桥接 | `warehouse_gazebo/config/*.yaml`、`worlds/*.sdf` | M3 |
| ros2_control | `warehouse_gazebo/config/ros2_control.yaml` | M3 |
| MoveIt | `warehouse_manipulation/config/*.yaml` + `warehouse_description/config/*.srdf` | M6 |
| 感知阈值（HSV/置信度） | `warehouse_perception/config/perception.yaml` | M5 |
| launch 开关 | `bringup.launch.py` 的声明参数 | M1 |

> **几何硬约束（M8 实测教训）**：底盘必须满足 **半轮距 > 半轴距**。Fortress 默认引擎 DART
> 不支持 ODE 的 `fdir1` 方向摩擦，原地转向只能靠四轮侧向擦地实现，于是"转向驱动力矩 ∝ 半轮距"
> 必须大于"擦地阻力矩 ∝ 半轴距"；否则**轮子照转、车体不转**，而 odom 由实测轮速积分，
> 会谎报 yaw（表现为 AMCL 与 Gazebo 真值不一致、导航原地"自认在转"）。
> 现存取值：轮距 0.40 / 轴距 0.30（半值 0.20 / 0.15）。改尺寸必须同步 5 处：`urdf`、
> `kinematics.py`、`base_driver.yaml`、`base_driver_node.py`、`test_kinematics.py`。
> 同时注意：各向同性摩擦下侧移不可行，故 Nav2 只按差速模型配置（`max_vel_y: 0.0`）。

### 待定项（需要拍板，标注在此以免遗忘）

| 编号 | 待定内容 | 现状与倾向 |
| --- | --- | --- |
| **D1** | 底盘抽象层（麦轮运动学 + 里程计）**放哪个包** | 目标固定的 8 包里没有"底盘"包。暂放在 `warehouse_bringup` 内独立子模块，并在 README 说明；若要更干净，建议向用户申请新增第 9 个包 `warehouse_base` |
| **D2** | ~~IMU 是否在节点内做姿态滤波~~ **已定稿（M2）** | 节点只做协议解析、量程换算与语义区分：`/imu/data` 带设备四元数、`/imu/data_raw` 以 `orientation_covariance[0] = -1` 明确标注"无姿态"；滤波交给外部节点（robot_localization / imu_filter_madgwick） |
| **D3** | 2D 激光是仿真真雷达还是从深度图投影生成 | 倾向仿真放真雷达（更接近真机），M3 定稿 |
| **D4** | WMS 指令是"ROS 服务"还是"MQTT/HTTP 网关" | 倾向先 ROS 服务（可测、无额外依赖），网关作为可选前端；M8 定稿 |
| **D5** | 系统时钟跳变时，IMU 的单调时间戳与其它节点的 ROS 时间戳如何对齐 | M2 实测 WSL2 系统时钟回跳 -1.1268 s；当前策略保证 IMU **自身单调**并在诊断报 `clock_skew_ms`。**M3 接入 EKF 时必须定稿**（多传感器必须同一时间基） |

---

## 8. 里程碑映射

| PDF 节 | 里程碑 | 本文对应章节 |
| --- | --- | --- |
| §2 架构与环境 | M1 | 全部（本文） |
| §3 IMU | M2 | §2 节点表、§3 话题表 |
| §5 仿真 | M3 | §1 依赖方向、§5 TF 树、§7 配置 |
| §4 Nav2 | M4 | §3 话题表、§6.1 时序 |
| §6 视觉 | M5 | §3 话题表、§4 服务、§5 规则 2 |
| §7 抓取 | M6 | §4 Action、§6.1 时序 |
| §8 容错 | M7 | §3 `/gripper/state`、§6.1 时序 |
| §9 调度 | M8 | §6.2 状态机、§4 SubmitTask |
