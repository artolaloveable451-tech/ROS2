"""Launch the task manager node (PDF section 9)."""

# 站点表用**字符串列表**而不是嵌套字典：rclpy 的参数只支持简单类型 + 数组，
# 嵌套字典传不进来。格式 "名称,x,y,yaw"，解析在节点里做（见 _parse_poses）。
#
# 默认站点：A3 取货点 (4.8, -0.58, -90°)。这个 y 不是随便取的 —— 它让机器人停在
# 周转箱近端面外 0.47 m 处（箱子在 y=-1.15、近端面 y=-1.05），与抓取站距一致；
# 而最终站距由 task_manager 的 ALIGNING 段用视觉闭环收尾（导航本身有 0.16~0.21 m 的横向散布）。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 参数文件放在**本包**的 share 下：让 task_manager 去读 warehouse_bringup 的 share
    # 会造成"运行时反向依赖"，谁先装谁后装都会变脆。
    manager_share = get_package_share_directory('warehouse_task_manager')
    default_params = os.path.join(manager_share, 'config', 'task_manager.yaml')

    declared_arguments = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时必须为 true（Nav2/感知/抓取都吃这个时钟）'),
        # 参数名必须**带包前缀**：launch 配置在同一个 context 里是全局的，用通用名 params_file
        # 会和 base_driver.launch.py 的同名参数互相覆盖 —— 实测 task_manager 因此拿到了
        # base_driver.yaml，反向也让底盘驱动拿到错的参数（odom/TF 异常）。
        DeclareLaunchArgument(
            'task_params_file', default_value=default_params,
            description='任务调度参数（站距、容差、站点表、超时与队列容量）'),
    ]

    manager = Node(
        package='warehouse_task_manager',
        executable='task_manager_node',
        name='task_manager',
        output='screen',
        parameters=[
            LaunchConfiguration('task_params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription(declared_arguments + [manager])
