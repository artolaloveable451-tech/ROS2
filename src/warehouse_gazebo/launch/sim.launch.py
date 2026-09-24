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
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SPAWN_DELAY_S = 4.0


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

    # 二者互斥：由 headless 开关决定，绝不允许同时起两个 Gazebo 进程
    gz_headless = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', '-v', verbose, '--headless-rendering', world_file],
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
                   '-z', '0.02', '-allow_renaming', 'false'],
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
            description='true = server-only + 离屏渲染（无 GUI，相机与激光依然可用）'),
        DeclareLaunchArgument(
            'verbose', default_value='2',
            description='Gazebo 日志级别 0-4'),
    ]

    return LaunchDescription(declared_arguments + [
        set_resource_path_ign,
        set_resource_path_gz,
        gz_headless,
        gz_with_gui,
        bridge,
        TimerAction(period=SPAWN_DELAY_S, actions=[spawn_robot]),
        spawn_controllers,
    ])
