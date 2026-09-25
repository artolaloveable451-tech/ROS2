"""Launch the Gazebo Fortress warehouse simulation (PDF section 5)."""

# 只负责仿真侧：起 Gazebo、桥接传感器、插入机器人、拉起控制器。
# 车体描述（robot_state_publisher）刻意**不在这里**——它由 bringup 统一提供，
# 否则会出现两个 /robot_description 发布者与互相打架的 TF。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 插入机器人前的等待时间：必须覆盖 Gazebo 的启动开销。
# 实测在 WSL2 软件渲染下，Gazebo 从进程启动到能接受 create 服务请求要 10 s 以上，
# 之前设 4 s 导致 create 失败、gz_ros2_control 插件根本没加载（控制器无人可绑）。
SPAWN_DELAY_S = 15.0


def _spawner(name: str) -> Node:
    """Build one controller spawner node."""
    return Node(
        package='controller_manager',
        executable='spawner',
        arguments=[name, '--controller-manager', '/controller_manager'],
        output='screen',
    )


def generate_launch_description():
    gazebo_share = get_package_share_directory('warehouse_gazebo')
    world_file = os.path.join(gazebo_share, 'worlds', 'warehouse.sdf')
    bridge_config = os.path.join(gazebo_share, 'config', 'ros_gz_bridge.yaml')
    models_path = os.path.join(gazebo_share, 'models')

    headless = LaunchConfiguration('headless')
    verbose = LaunchConfiguration('verbose')

    # 让 world 里的 <include> model://shelf / model://tote 找得到
    # （Fortress 读 IGN_GAZEBO_RESOURCE_PATH，Garden+ 读 GZ_SIM_RESOURCE_PATH，两个都设）
    set_resource_path_ign = AppendEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH', value=models_path)
    set_resource_path_gz = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH', value=models_path)

    # 渲染环境显式固定（实测教训，别删）：
    #   同一个 `ign gazebo -s -r <world>` 命令，直接在 shell 里跑稳定，但作为 launch
    #   子进程会 abort（日志出现 EGL/Rendering/terminate）。把 DISPLAY 与软件 GL 显式
    #   设进子进程环境后即可稳定推进 /clock，相机与激光也随之出图。
    set_display = SetEnvironmentVariable(
        name='DISPLAY', value=os.environ.get('DISPLAY', ':0'))
    set_software_gl = SetEnvironmentVariable(name='LIBGL_ALWAYS_SOFTWARE', value='1')
    set_gallium_driver = SetEnvironmentVariable(name='GALLIUM_DRIVER', value='llvmpipe')

    # 系统插件路径：不加这条，Gazebo 会报
    #   Failed to load system plugin [gz_ros2_control-system] : couldn't find shared library
    # 症状很隐蔽：机器人插入成功、/clock 与传感器全正常，只是没有 controller_manager，
    # 于是控制器无处绑定、/joint_states 无数据、底盘不动。
    set_plugin_path_ign = AppendEnvironmentVariable(
        name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH', value='/opt/ros/humble/lib')
    set_plugin_path_gz = AppendEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH', value='/opt/ros/humble/lib')

    # 二者互斥：由 headless 开关决定，绝不允许同时起两个 Gazebo 进程。
    #
    # 关于 --headless-rendering（实测结论，勿轻易改回）：
    #   在 WSL2 + 默认 OGRE2 引擎下加该标志会直接 abort（std::terminate），
    #   而 `-s`（server-only）+ 默认引擎 + WSLg 提供的 DISPLAY 能稳定推进 /clock，
    #   相机/激光等渲染相关传感器也随之可用。故这里只用 -s 表达"无 GUI"。
    gz_headless = ExecuteProcess(
        cmd=['ign', 'gazebo', '-s', '-r', '-v', verbose, world_file],
        output='screen',
        condition=IfCondition(headless),
    )
    gz_with_gui = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', '-v', verbose, world_file],
        output='screen',
        condition=UnlessCondition(headless),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_warehouse_robot',
        output='screen',
        arguments=['-name', 'warehouse_robot', '-topic', '/robot_description',
                   '-x', LaunchConfiguration('spawn_x'),
                   '-y', LaunchConfiguration('spawn_y'),
                   '-z', '0.02', '-Y', LaunchConfiguration('spawn_yaw'),
                   '-allow_renaming', 'false'],
    )

    # 控制器必须在模型插入之后才能绑定关节：
    # 用 create 进程退出作为触发，而不是猜一个固定延时（猜延时在慢机器上必翻车）
    spawn_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[
                _spawner('joint_state_broadcaster'),
                _spawner('wheel_velocity_controller'),
                _spawner('arm_controller'),
                _spawner('gripper_controller'),
            ],
        )
    )

    declared_arguments = [
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='true = server-only（无 GUI 窗口；渲染仍走 DISPLAY，见上方实测说明）'),
        DeclareLaunchArgument(
            'verbose', default_value='2',
            description='Gazebo 日志级别 0-4'),
        # 出生位姿：M5 需要让机器人面向货架（相机水平视场只有 ±34°）
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
    ]

    return LaunchDescription(declared_arguments + [
        set_resource_path_ign,
        set_resource_path_gz,
        set_display,
        set_software_gl,
        set_gallium_driver,
        set_plugin_path_ign,
        set_plugin_path_gz,
        gz_headless,
        gz_with_gui,
        bridge,
        TimerAction(period=SPAWN_DELAY_S, actions=[spawn_robot]),
        spawn_controllers,
    ])
