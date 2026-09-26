"""Launch the Nav2 stack for the warehouse robot (PDF section 4)."""

# 组合方式：拉官方 nav2_bringup 的**两个** launch，而不是一个 bringup_launch.py。
#
# 为什么必须拆开：官方 bringup_launch.py 会**同时**拉起两个生命周期管理器
# （localization 与 navigation）。在 WSL 软件渲染 + 仿真同时启动的负载下会出现竞态，
# 症状极具误导性：Nav2 只起了一半（amcl 是 active，map_server 停在 unconfigured，
# planner/controller 根本不在），却仍能对 NavigateToPose 回 **SUCCEEDED**，机器人一步没动。
# 全量回归就是这么把它抓出来的。
#
# 更关键的是**顺序**：导航代价地图在**配置期**就要求 map->odom，早一步起就会 configure
# 失败，而生命周期管理器**不会重试**、直接放弃整支（实测：AMCL 还没发出 map->odom 时
# planner_server 永远停在 unconfigured）。固定延时赌不起，所以这里提供 stage 参数，
# 由调用方按**条件**分阶段启动：
#   stage:=localization  只起 map_server + amcl
#   stage:=navigation    只起 planner/controller/bt 等
#   stage:=both（默认）  本地化立即起，导航延迟 WAREHOUSE_NAV2_STAGE_DELAY 秒（给人手跑用）
# 验收脚本走前两种：起本地化 -> 等到 map->odom 真的可解析 -> 再起导航。
#
# 实现上刻意**不使用 OpaqueFunction**：include 必须静态可见。组合封装型 launch 的契约是
# "展开后必须真的有 include 转发出去"，由 test_bringup_topology.py 检查；把 include 藏进
# OpaqueFunction 内部会让它看不到，被判成"空壳接线"（本轮实测被这条测试拦下）。
# 所以三个 include 都在顶层声明，用 IfCondition + PythonExpression 按 stage 取舍。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

STAGE_DELAY_S = float(os.environ.get('WAREHOUSE_NAV2_STAGE_DELAY', '12.0'))


def generate_launch_description():
    bringup_share = get_package_share_directory('warehouse_bringup')
    nav2_share = get_package_share_directory('nav2_bringup')

    default_params = os.path.join(bringup_share, 'config', 'nav2_params.yaml')
    default_map = os.path.join(bringup_share, 'maps', 'warehouse.yaml')
    stage = LaunchConfiguration('stage')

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
        DeclareLaunchArgument(
            'stage', default_value='both',
            description='both=本地化+延迟导航；localization=只起本地化；navigation=只起导航'),
    ]

    # 组合式（component container）在 WSL 软件渲染下偶发启动超时，先用进程式，稳优先
    common_arguments = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'params_file': LaunchConfiguration('params_file'),
        'autostart': 'true',
        'use_composition': 'False',
        'use_respawn': 'False',
    }
    localization_arguments = dict(common_arguments, map=LaunchConfiguration('map'))

    localization_source = PythonLaunchDescriptionSource(
        os.path.join(nav2_share, 'launch', 'localization_launch.py'))
    navigation_source = PythonLaunchDescriptionSource(
        os.path.join(nav2_share, 'launch', 'navigation_launch.py'))

    # stage != navigation -> 起本地化
    localization = IncludeLaunchDescription(
        localization_source,
        launch_arguments=localization_arguments.items(),
        condition=IfCondition(PythonExpression(["'", stage, "' != 'navigation'"])),
    )

    # stage == navigation -> 立刻起导航（调用方已自行等过 map->odom）
    navigation_now = IncludeLaunchDescription(
        navigation_source,
        launch_arguments=common_arguments.items(),
        condition=IfCondition(PythonExpression(["'", stage, "' == 'navigation'"])),
    )

    # stage == both -> 本地化之后延迟一段再起导航（给人手一把拉起整栈用）
    navigation_delayed = TimerAction(
        period=STAGE_DELAY_S,
        actions=[
            IncludeLaunchDescription(
                navigation_source,
                launch_arguments=common_arguments.items(),
                condition=IfCondition(PythonExpression(["'", stage, "' == 'both'"])),
            ),
        ],
    )

    return LaunchDescription(
        declared_arguments + [localization, navigation_now, navigation_delayed])
