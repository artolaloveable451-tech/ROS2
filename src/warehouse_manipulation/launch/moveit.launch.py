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


def load_yaml(path):
    """Load a MoveIt parameter YAML file."""
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def load_default_config(name):
    """Load one of MoveIt's own default config files (same idea as deriving Nav2 params)."""
    # moveit_configs_utils 的 Python 模块在本机导入不了，但它的 default_configs 目录是
    # 随 ros-humble-moveit 一起装上的 —— 直接读官方文件，比手抄规划器参数表可靠。
    share = get_package_share_directory('moveit_configs_utils')
    return load_yaml(os.path.join(share, 'default_configs', name))


def generate_launch_description():
    description_share = get_package_share_directory('warehouse_description')
    manipulation_share = get_package_share_directory('warehouse_manipulation')

    xacro_file = os.path.join(description_share, 'urdf', 'warehouse_robot.urdf.xacro')
    srdf_file = os.path.join(description_share, 'config', 'warehouse_robot.srdf')
    config_dir = os.path.join(manipulation_share, 'config')

    with open(srdf_file, encoding='utf-8') as handle:
        semantic_description = handle.read()

    # 结构与官方 default_configs 一致：骨架取 ompl_planning.yaml（注意里面是**单数**
    # planning_plugin），规划器参数表取 ompl_defaults.yaml，再按本机机械臂补组级配置。
    ompl_pipeline = load_default_config('ompl_planning.yaml')
    ompl_pipeline['planning_plugins'] = ['ompl_interface/OMPLPlanner']
    ompl_pipeline['planner_configs'] = load_default_config('ompl_defaults.yaml')['planner_configs']
    ompl_pipeline['arm'] = {
        'default_planner_config': 'RRTConnect',
        'planner_configs': ['RRTConnect', 'RRTstar'],
        'projection_evaluator': 'joints(arm_joint_1,arm_joint_2)',
        'longest_valid_segment_fraction': 0.01,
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
                # 同一份配置给两遍，因为 move_group 里读它的地方有两处、键名还不一样：
                #   规划管线（PlanningPipeline）按管线名取 ompl.planning_plugins（复数列表）；
                #   move_group 能力层（MoveGroupContext）取的是**单数 planning_plugin**。
                # 官方 default_configs/ompl_planning.yaml 里给的正是单数 planning_plugin。
                # 只给复数那份时能力层退回默认的 CHOMP，日志为
                #   "MoveGroup context using planning plugin chomp_interface/CHOMPPlanner"
                #   + "Only joint-space goals are supported" / "Invalid goal constraints"，
                # 笛卡尔位姿目标 0.2 s 内被拒（M6 实测，这是修错参数的第三轮，前后对比日志为证）。
                'ompl': ompl_pipeline,
                **ompl_pipeline,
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
