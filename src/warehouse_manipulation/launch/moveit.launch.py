"""Launch MoveIt move_group for the warehouse arm (PDF section 7)."""

# 只起 move_group 一个节点：机器人描述由 bringup 的 robot_state_publisher 统一发布
# （这里传 publish_robot_description=False，避免第二个 /robot_description 发布者）。
# OMPL 配置**内联在参数里**而不是再开一个 YAML 文件：本机没有 moveit_resources_* 模板可抄，
# 少一个文件就少一处不一致；规划器选 RRTConnect（6 轴臂过狭窄货架时的稳妥选择）。

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

REQUEST_ADAPTERS = ' '.join([
    'default_planner_request_adapters/AddTimeOptimalParameterization',
    'default_planner_request_adapters/ResolveConstraintFrames',
    'default_planner_request_adapters/FixWorkspaceBounds',
    'default_planner_request_adapters/FixStartStateBounds',
    'default_planner_request_adapters/FixStartStateCollision',
    'default_planner_request_adapters/FixStartStatePathConstraints',
])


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

    ompl_pipeline = {
        'planning_plugin': 'ompl_interface/OMPLPlanner',
        'request_adapters': REQUEST_ADAPTERS,
        'start_state_max_bounds_error': 0.1,
        'arm': {
            'default_planner_config': 'RRTConnect',
            'planner_configs': {
                'RRTConnect': {'type': 'geometric::RRTConnect', 'range': 0.0},
            },
        },
    }

    declared_arguments = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时必须为 true，否则规划出来的轨迹时间戳对不上'),
        DeclareLaunchArgument(
            'xacro_file', default_value=xacro_file,
            description='车体 xacro（与 bringup 用同一份，保证 TF 与规划模型一致）'),
    ]

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[
            {
                'robot_description': ParameterValue(
                    Command(['xacro ', LaunchConfiguration('xacro_file')]), value_type=str),
                'robot_description_semantic': semantic_description,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'planning_pipelines': ['ompl'],
                'default_planning_pipeline': 'ompl',
                'ompl': ompl_pipeline,
                # 描述统一由 bringup 的 robot_state_publisher 发布
                'publish_robot_description': False,
                'publish_robot_description_semantic': False,
                # 控制器由 ros2_control 管理，MoveIt 只负责规划与下发轨迹
                'moveit_manage_controllers': False,
                'trajectory_execution': {
                    'allowed_start_tolerance': 0.05,
                    'execution_duration_monitoring': True,
                },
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
            load_yaml(os.path.join(config_dir, 'moveit_controllers.yaml')),
        ],
    )

    return LaunchDescription(declared_arguments + [move_group])
