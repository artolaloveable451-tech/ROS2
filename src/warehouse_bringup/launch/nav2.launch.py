"""Launch the Nav2 stack for the warehouse robot (PDF section 4)."""

# 只做组合：把官方 nav2_bringup 的 bringup_launch.py 拉起来，喂给它我们的参数与地图。
# 不自己拼 map_server/amcl/controller_server…：官方 launch 已经处理好生命周期管理与顺序，
# 手写一遍只会引入"漏了 lifecycle manager"这类难查问题。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory('warehouse_bringup')
    nav2_share = get_package_share_directory('nav2_bringup')

    default_params = os.path.join(bringup_share, 'config', 'nav2_params.yaml')
    default_map = os.path.join(bringup_share, 'maps', 'warehouse.yaml')

    declared_arguments = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Nav2 参数（从官方默认派生，改动见 config/nav2_params.README.md）'),
        DeclareLaunchArgument(
            'map', default_value=default_map,
            description='占据栅格地图（由 tools/generate_map.py 按 world 几何生成）'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时为 true；Nav2 全部节点都吃这个参数'),
    ]

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': LaunchConfiguration('params_file'),
            'autostart': 'true',
            'slam': 'False',
            # 组合式（component container）在 WSL 软件渲染下偶发启动超时，先用进程式，稳优先
            'use_composition': 'False',
            'use_respawn': 'False',
        }.items(),
    )

    return LaunchDescription(declared_arguments + [nav2])
