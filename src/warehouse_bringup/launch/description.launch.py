"""车体描述启动：xacro 展开为 robot_description 交给 robot_state_publisher."""

# 这是 TF 树的根，M2/M3 的传感器帧与关节链都会挂到它下面，所以它必须最先起来。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_xacro = os.path.join(
        get_package_share_directory('warehouse_description'),
        'urdf',
        'warehouse_robot.urdf.xacro',
    )

    declared_arguments = [
        DeclareLaunchArgument(
            'xacro_file',
            default_value=default_xacro,
            description='车体 xacro 文件；换车型只改这一个参数',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='仿真时必须为 true，否则 TF 时间戳与 /clock 不一致',
        ),
        DeclareLaunchArgument(
            'publish_frequency',
            default_value='30.0',
            description='TF 发布频率（Hz）',
        ),
    ]

    xacro_file = LaunchConfiguration('xacro_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    publish_frequency = LaunchConfiguration('publish_frequency')

    # xacro 里的数学表达式在启动时才求值，所以这里必须走 Command 而不是读文件
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            'publish_frequency': publish_frequency,
        }],
    )

    return LaunchDescription(declared_arguments + [robot_state_publisher_node])
