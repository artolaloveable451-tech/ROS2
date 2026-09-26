"""Topology contract tests for the top-level launch file (PDF section 2)."""

# 测什么、为什么值得测：
#   1. 参数面（声明了哪些开关）是上层脚本与运维的契约，改名会静默破坏调用方 —— 用测试钉住；
#   2. bringup 的结构约束是"只做组合、不写业务"，所以它自己不允许出现 Node —— 用测试钉住；
#   3. 被 include 的子系统必须能被真正展开，并带来预期的节点 —— 防止"空头支票式接线"；
#   4. 接线清单（WIRED_SUBSYSTEM_FILES）是 launch / 文档 / 测试三者的共同契约，
#      改一处就必须同时改另外两处。
#
# 风格约定（见 README）：docstring 一律英文且摘要行以 ASCII 句点结尾，中文只用于注释。

import importlib.util
import os
import re

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

# 与 docs/architecture.md 的 launch 开关表保持一致
EXPECTED_ARGUMENTS = {
    'use_sim_time',
    'start_description',
    'start_imu',
    'imu_mock',
    'start_base_driver',
    'start_gazebo',
    'gazebo_headless',
    'start_nav2',
    'start_perception',
    'start_moveit',
    'start_task_manager',
}

# 已接线的子系统清单：M1 车体描述、M2 IMU、M3 底盘驱动 + Gazebo、M4 Nav2、M5 视觉感知、
# M6 MoveIt（move_group + 抓取动作服务器）、M8 任务调度
WIRED_SUBSYSTEM_FILES = {
    'description.launch.py',
    'imu.launch.py',
    'base_driver.launch.py',
    'sim.launch.py',
    'nav2.launch.py',
    'perception.launch.py',
    'moveit.launch.py',
    'grasp.launch.py',
    'task_manager.launch.py',
}

LAUNCH_FILE_NAME = 'bringup.launch.py'
LAUNCH_FILE_PATTERN = re.compile(r'([A-Za-z0-9_]+\.launch\.py)')

# 每个子系统展开后必须出现的节点包名；None 表示该 launch 只是"组合封装"
# （nav2.launch.py 转发官方 nav2_bringup，自身不声明 Node）
EXPECTED_NODE_PACKAGES = {
    'description.launch.py': 'robot_state_publisher',
    'imu.launch.py': 'warehouse_imu',
    'base_driver.launch.py': 'warehouse_bringup',
    'sim.launch.py': 'ros_gz_bridge',
    'nav2.launch.py': None,
    'perception.launch.py': 'warehouse_perception',
    'moveit.launch.py': 'moveit_ros_move_group',
    'grasp.launch.py': 'warehouse_manipulation',
    'task_manager.launch.py': 'warehouse_task_manager',
}


def _launch_file_path():
    """Return the launch file path, preferring the installed share directory."""
    share_path = os.path.join(
        get_package_share_directory('warehouse_bringup'), 'launch', LAUNCH_FILE_NAME)
    if os.path.exists(share_path):
        return share_path
    return os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', 'launch', LAUNCH_FILE_NAME))


def _load_module():
    path = _launch_file_path()
    spec = importlib.util.spec_from_file_location('bringup_launch_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _include_actions(launch_description):
    return [e for e in launch_description.entities if isinstance(e, IncludeLaunchDescription)]


def _include_file_name(include_action):
    """Extract the launch file name from the source's public location string."""
    location = include_action.launch_description_source.location
    match = LAUNCH_FILE_PATTERN.search(location)
    assert match is not None, f'无法从 location 解析 launch 文件名: {location}'
    return match.group(1)


def _include_by_file(launch_description, file_name):
    """Return the include action for one subsystem, or fail with the actual list."""
    available = {}
    for action in _include_actions(launch_description):
        available[_include_file_name(action)] = action
    assert file_name in available, (
        f'顶层未组合 {file_name}；实际组合的是 {sorted(available)}')
    return available[file_name]


@pytest.fixture(scope='module')
def launch_description():
    return _load_module().generate_launch_description()


def test_launch_file_exists_on_share(launch_description):
    assert os.path.exists(_launch_file_path()), 'launch 文件必须能被安装到 share 目录'


def test_returns_launch_description(launch_description):
    assert isinstance(launch_description, LaunchDescription)


def test_declares_exactly_the_documented_arguments(launch_description):
    declared = {
        entity.name
        for entity in launch_description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    missing = EXPECTED_ARGUMENTS - declared
    unexpected = declared - EXPECTED_ARGUMENTS
    assert not missing, f'缺少文档承诺的开关: {sorted(missing)}'
    assert not unexpected, (
        f'出现了未在 docs/architecture.md 记录的开关: {sorted(unexpected)}；'
        '请先更新拓扑文档再改 launch'
    )


def test_bringup_composes_and_does_not_run_business_nodes(launch_description):
    """Bringup must compose subsystems only, never start business nodes itself."""
    own_nodes = [entity for entity in launch_description.entities if isinstance(entity, Node)]
    assert own_nodes == [], (
        'warehouse_bringup 只允许通过 include 组合子系统，'
        f'但它自己声明了 Node: {[n.node_package for n in own_nodes]}'
    )


def test_includes_exactly_the_wired_subsystems(launch_description):
    actual = {_include_file_name(action) for action in _include_actions(launch_description)}
    assert actual == WIRED_SUBSYSTEM_FILES, (
        f'接线清单不一致：实际 {sorted(actual)}，期望 {sorted(WIRED_SUBSYSTEM_FILES)}；'
        '接线变化必须同时更新 docs/architecture.md 与本测试'
    )


@pytest.mark.parametrize('file_name', sorted(WIRED_SUBSYSTEM_FILES))
def test_wired_subsystem_really_brings_up_its_node(launch_description, file_name):
    """Expand each include and assert the node it must bring up."""
    # 不解析路径字符串、不碰私有属性：用 PythonLaunchDescriptionSource 的公开方法
    # try_get_launch_description_without_context() 真展开一次。
    include = _include_by_file(launch_description, file_name)
    source = include.launch_description_source

    included = source.try_get_launch_description_without_context()
    assert included is not None, f'{file_name} 无法在无上下文条件下解析'

    expected_package = EXPECTED_NODE_PACKAGES[file_name]
    if expected_package is None:
        # 组合封装型子系统（nav2.launch.py 转发官方 nav2_bringup）自身没有 Node，
        # 必须真的转发一个 include 出去，否则就是"空壳接线"
        inner_includes = [e for e in included.entities
                          if isinstance(e, IncludeLaunchDescription)]
        assert inner_includes, f'{file_name} 声明为组合封装，但展开后没有任何 include'
        return

    node_packages = [entity.node_package for entity in included.entities
                     if isinstance(entity, Node)]
    assert expected_package in node_packages, (
        f'{file_name} 应启动 {expected_package}，实际为: {node_packages}')


def test_imu_subsystem_launch_file_is_installed():
    share_path = os.path.join(
        get_package_share_directory('warehouse_imu'), 'launch', 'imu.launch.py')
    assert os.path.exists(share_path), 'warehouse_imu 的 launch 文件必须安装到 share'


def test_gazebo_subsystem_launch_file_is_installed():
    share_path = os.path.join(
        get_package_share_directory('warehouse_gazebo'), 'launch', 'sim.launch.py')
    assert os.path.exists(share_path), 'warehouse_gazebo 的 launch 文件必须安装到 share'


def _flatten_substitutions(value):
    """Flatten arbitrarily nested substitution containers into one flat list."""
    if isinstance(value, (list, tuple)):
        flattened = []
        for item in value:
            flattened.extend(_flatten_substitutions(item))
        return flattened
    return [value]


def _performed_command(entity, context):
    """Flatten an ExecuteProcess command into one string (launch nests cmd parts)."""
    from launch.utilities import perform_substitutions

    return ' '.join(perform_substitutions(context, _flatten_substitutions(entity.cmd)))


def _context_with_declared_defaults(entities):
    """Build a LaunchContext filled with every declared argument default."""
    # cmd 里会出现 LaunchConfiguration('verbose') 这类替换；没有这些默认值，
    # 求值会抛 SubstitutionFailure（这正是上一版的失败原因）。
    from launch import LaunchContext
    from launch.utilities import perform_substitutions

    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument) and entity.default_value is not None:
            context.launch_configurations[entity.name] = perform_substitutions(
                context, _flatten_substitutions(entity.default_value))
    return context


def _first_command_text(entity):
    """Return the literal first token of an ExecuteProcess command, or ''."""
    parts = _flatten_substitutions(entity.cmd)
    return getattr(parts[0], 'text', '') if parts else ''


def test_sim_launch_starts_exactly_one_gazebo_process():
    """Headless and GUI branches must be mutually exclusive."""
    from launch.actions import ExecuteProcess

    share_path = os.path.join(
        get_package_share_directory('warehouse_gazebo'), 'launch', 'sim.launch.py')
    spec = importlib.util.spec_from_file_location('sim_launch_under_test', share_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    entities = module.generate_launch_description().entities
    # 注意：launch_ros 的 Node 是 ExecuteProcess 的子类，所以这里用精确类型过滤，
    # 只留下本文件自己起的裸进程（也就是两个互斥的 ign gazebo 分支）。
    gazebo_processes = [
        entity for entity in entities
        if type(entity) is ExecuteProcess and _first_command_text(entity) == 'ign'
    ]
    assert len(gazebo_processes) == 2, '应恰好有无头/带 GUI 两个互斥分支'
    assert all(entity.condition is not None for entity in gazebo_processes), (
        '两个 Gazebo 分支都必须带条件，否则会同时启动')
    condition_types = {type(entity.condition).__name__ for entity in gazebo_processes}
    assert condition_types == {'IfCondition', 'UnlessCondition'}, (
        f'两个分支的条件必须互补，实际 {condition_types}')
