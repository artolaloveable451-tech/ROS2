"""Launch the mecanum base driver (simulation and real hardware share it)."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    parameters_file = os.path.join(
        get_package_share_directory('warehouse_bringup'), 'config', 'base_driver.yaml')

    declared_arguments = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时必须为 true'),
        DeclareLaunchArgument(
            'params_file', default_value=parameters_file,
            description='底盘参数文件（轮径、轴距、话题名）'),
    ]

    base_driver = Node(
        package='warehouse_bringup',
        executable='base_driver_node',
        name='base_driver',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription(declared_arguments + [base_driver])
