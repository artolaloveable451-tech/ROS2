"""Launch the warehouse IMU node with its YAML parameters."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('warehouse_imu'), 'config', 'imu.yaml')

    declared_arguments = [
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='IMU 参数文件；标定结果改这里，不改代码'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时必须为 true，否则时间戳与 /clock 不一致'),
        DeclareLaunchArgument(
            'port', default_value='/dev/ttyUSB0',
            description='串口设备（mock=true 时忽略）'),
        DeclareLaunchArgument(
            'baudrate', default_value='115200',
            description='串口波特率'),
        DeclareLaunchArgument(
            'mock', default_value='false',
            description='true = 用内置 mock 字节流，无需硬件即可全链路验证'),
        DeclareLaunchArgument(
            'frame_id', default_value='imu_link',
            description='IMU 帧名，必须与 URDF 中的 imu_link 一致'),
    ]

    imu_node = Node(
        package='warehouse_imu',
        executable='imu_node',
        name='imu_node',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'port': LaunchConfiguration('port'),
                'baudrate': LaunchConfiguration('baudrate'),
                'mock': LaunchConfiguration('mock'),
                'frame_id': LaunchConfiguration('frame_id'),
            },
        ],
    )

    return LaunchDescription(declared_arguments + [imu_node])
