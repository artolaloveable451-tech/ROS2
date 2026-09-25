"""Launch the grasp action server with robot description and semantics."""

# 为什么必须用 launch 而不是 `ros2 run`：
#   MoveGroupInterface 从**本节点**的参数服务器读 robot_description / robot_description_semantic
#   来构造机器人模型。裸 `ros2 run` 没传这两个参数时，它会去订阅话题等 10 s，
#   然后以 "Unable to construct robot model" 直接 abort（本轮实测踩过）。
#   这里的参数与 move_group 同源（同一份 xacro + 同一份 SRDF），保证两者模型一致。

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(path):
    """Load a MoveIt parameter YAML file."""
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def generate_launch_description():
    description_share = get_package_share_directory('warehouse_description')
    manipulation_share = get_package_share_directory('warehouse_manipulation')

    xacro_file = os.path.join(description_share, 'urdf', 'warehouse_robot.urdf.xacro')
    srdf_file = os.path.join(description_share, 'config', 'warehouse_robot.srdf')
    config_dir = os.path.join(manipulation_share, 'config')

    with open(srdf_file, encoding='utf-8') as handle:
        semantic_description = handle.read()

    declared_arguments = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时必须为 true，否则轨迹时间戳与仿真时钟不一致'),
        DeclareLaunchArgument(
            'xacro_file', default_value=xacro_file,
            description='车体 xacro（与 bringup / move_group 用同一份）'),
    ]

    grasp_server = Node(
        package='warehouse_manipulation',
        executable='grasp_action_server',
        name='grasp_action_server',
        output='screen',
        parameters=[
            {
                'robot_description': ParameterValue(
                    Command(['xacro ', LaunchConfiguration('xacro_file')]), value_type=str),
                'robot_description_semantic': semantic_description,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            },
            # MoveIt 要求这两个文件挂在特定命名空间下：
            #   kinematics.yaml   -> robot_description_kinematics.<group>.*
            #   joint_limits.yaml -> robot_description_planning.joint_limits.*
            # 直接平铺传入时参数不会出现在期望的命名空间里 —— 表现为 /compute_ik 一律 NO_IK_SOLUTION
            # （M6 实测：三个探针全 -21，排查后发现 robot_description_kinematics 未设置）。
            {
                'robot_description_kinematics': load_yaml(
                    os.path.join(config_dir, 'kinematics.yaml')),
                'robot_description_planning': load_yaml(
                    os.path.join(config_dir, 'joint_limits.yaml')),
            },
        ],
    )

    return LaunchDescription(declared_arguments + [grasp_server])
