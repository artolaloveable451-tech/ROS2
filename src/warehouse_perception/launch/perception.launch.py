"""Launch the RGB-D object perception node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('warehouse_perception'), 'config', 'perception.yaml')

    declared_arguments = [
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='感知参数文件（HSV 阈值与深度标定量都在这里）'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时为 true，否则 TF 时间戳与图像时间戳对不上'),
        DeclareLaunchArgument(
            'label', default_value='blue_tote',
            description='目标标签，会写进 BoxDetection.label'),
    ]

    perception_node = Node(
        package='warehouse_perception',
        executable='object_perception_node',
        name='object_perception_node',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'label': LaunchConfiguration('label'),
            },
        ],
    )

    return LaunchDescription(declared_arguments + [perception_node])
