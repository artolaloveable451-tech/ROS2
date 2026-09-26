"""warehouse_robot 顶层启动：按开关组合子系统（PDF §2）."""

# 设计原则：
#   * 这里只做"按开关组合子系统"，不写业务逻辑；
#   * 所有子系统开关在 M1 就声明完毕 —— 上层脚本与测试依赖这个参数面，
#     后续里程碑只负责把开关接到真实 launch 上，不再改参数名；
#   * 仿真与真机的差别由 use_sim_time 与具体驱动 launch 决定，业务节点无感知。

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_share = FindPackageShare('warehouse_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # 车体描述（TF 树根）：M1 已可用
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([bringup_share, 'launch', 'description.launch.py'])
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('start_description')),
    )

    # IMU 感知（M2）
    imu = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('warehouse_imu'), 'launch', 'imu.launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'mock': LaunchConfiguration('imu_mock'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_imu')),
    )

    # 底盘抽象层（M3）：/cmd_vel <-> 四轮速度 + 里程计；仿真与真机共用同一个节点
    base_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([bringup_share, 'launch', 'base_driver.launch.py'])
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('start_base_driver')),
    )

    # Gazebo 仿真（M3）：只含仿真侧；机器人描述仍由上面的 description 提供，避免双发布者
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution(
                [FindPackageShare('warehouse_gazebo'), 'launch', 'sim.launch.py'])
        ]),
        launch_arguments={'headless': LaunchConfiguration('gazebo_headless')}.items(),
        condition=IfCondition(LaunchConfiguration('start_gazebo')),
    )

    # 导航（M4）：官方 nav2_bringup 的组合封装 + 我们的参数与地图
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([bringup_share, 'launch', 'nav2.launch.py'])
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('start_nav2')),
    )

    # 视觉感知（M5）：RGB-D 检测 -> base_link 下的 3D 位姿
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution(
                [FindPackageShare('warehouse_perception'), 'launch', 'perception.launch.py'])
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('start_perception')),
    )

    # 机械臂规划（M6）：move_group。默认关闭 —— 抓取链需要它时显式打开，
    # 否则每次只跑导航也要多背一个 MoveIt 进程
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution(
                [FindPackageShare('warehouse_manipulation'), 'launch', 'moveit.launch.py'])
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('start_moveit')),
    )

    # 抓取动作服务器（M6/M8）：MoveGroupInterface 的实现节点，与 move_group 共用同一份
    # xacro + SRDF，所以必须跟着 move_group 一起起。
    # 为什么不能省：M8 端到端实测 bringup 只起 move_group 时 `/grasp_box` **根本不存在**，
    # 而 `ros2 action list` 仍会列出它（图里只有客户端也会列），于是验收门槛假阳性，
    # 任务一路跑到 GRASPING 才报 "/grasp_box 不可用" —— 白跑一整轮。
    grasp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution(
                [FindPackageShare('warehouse_manipulation'), 'launch', 'grasp.launch.py'])
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('start_moveit')),
    )

    # 任务调度（M8）：接收 WMS 指令，编排 Nav2 导航 + 视觉伺服对准 + 机械臂抓放
    task_manager = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('warehouse_task_manager'),
                                  'launch', 'task_manager.launch.py'])
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('start_task_manager')),
    )
    # 重要：start_nav2 是**真接线**的（会拉起一整套 Nav2）。调用方不要"既传 start_nav2:=true
    # 又单独 ros2 launch nav2.launch.py" —— 那会起两套 Nav2（两个 map_server、两个 amcl、
    # 两个生命周期管理器），服务响应互相抢占，症状是 "Failed to change state for node:
    # map_server"、ros2 lifecycle get 时好时坏、Nav2 只起一半却仍对导航目标回 SUCCEEDED。
    # 规则：**Nav2 全流程只允许一个实例**。（本节注释曾写成"未接线"，害验收脚本踩过这个坑。）

    declared_arguments = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时置 true；真机保持 false'),
        DeclareLaunchArgument(
            'start_description', default_value='true',
            description='启动 robot_state_publisher（TF 树根）'),
        DeclareLaunchArgument(
            'start_imu', default_value='false',
            description='[M2] 启动 IMU 节点（真机路径；仿真时由 Gazebo 传感器提供 IMU，二者互斥）'),
        DeclareLaunchArgument(
            'imu_mock', default_value='false',
            description='[M2] IMU 使用内置 mock 字节流（无硬件联调用）'),
        DeclareLaunchArgument(
            'start_base_driver', default_value='true',
            description='[M3] 启动底盘驱动（/cmd_vel -> 四轮，轮速 -> /odom 与 TF）'),
        DeclareLaunchArgument(
            'start_gazebo', default_value='false',
            description='[M3] 启动 Gazebo 仿真、传感器桥接与 ros2_control'),
        DeclareLaunchArgument(
            'gazebo_headless', default_value='true',
            description='[M3] Gazebo 无头运行（server-only；渲染走 DISPLAY）'),
        DeclareLaunchArgument(
            'start_nav2', default_value='false',
            description='[M4] 启动 Nav2 导航栈'),
        DeclareLaunchArgument(
            'start_perception', default_value='false',
            description='[M5] 启动视觉感知节点'),
        DeclareLaunchArgument(
            'start_moveit', default_value='false',
            description='[M6] 启动 MoveIt move_group'),
        DeclareLaunchArgument(
            'start_task_manager', default_value='false',
            description='[M8] 启动任务调度节点'),
    ]

    return LaunchDescription(declared_arguments + [
        description, imu, base_driver, simulation, navigation, perception, moveit, grasp,
        task_manager,
    ])
