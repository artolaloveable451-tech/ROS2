"""Topology contract tests for the top-level launch file (PDF section 2)."""

# 测什么、为什么值得测：
#   1. 参数面（声明了哪些开关）是上层脚本与运维的契约，改名会静默破坏调用方 —— 用测试钉住；
#   2. bringup 的结构约束是"只做组合、不写业务"，所以它自己不允许出现 Node —— 用测试钉住；
#   3. 被 include 的子 launch 必须能被真正展开，并且带来预期的节点 —— 防止"空头支票式接线"。
#
# 风格约定（见 README）：docstring 一律英文且摘要行以 ASCII 句点结尾，中文只用于注释。
# 原因：ament_pep257 只认 '.'（中文句号判 D400/D415），多行 docstring 的摘要必须落在第二行（D213）。
#
# 这些断言与 docs/architecture.md 第 7、8 节一一对应；改拓扑就必须同时改文档与这里。

import importlib.util
import os

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

# 与 docs/architecture.md 的 launch 开关表保持一致（新增开关必须同时改文档与这里）
EXPECTED_ARGUMENTS = {
    'use_sim_time',
    'start_description',
    'start_imu',
    'start_gazebo',
    'start_nav2',
    'start_perception',
    'start_moveit',
    'start_task_manager',
}

LAUNCH_FILE_NAME = 'bringup.launch.py'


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


def test_includes_exactly_one_subsystem(launch_description):
    assert len(_include_actions(launch_description)) == 1, 'M1 阶段顶层只应组合车体描述子系统'


def test_included_subsystem_really_starts_robot_state_publisher(launch_description):
    """Actually expand the include and check the node it brings up."""
    # 不解析路径字符串、不碰私有属性：用 PythonLaunchDescriptionSource 的公开方法
    # try_get_launch_description_without_context() 真展开一次，断言它确实启动了
    # robot_state_publisher。这才是"接线不是空头支票"的证据。
    include = _include_actions(launch_description)[0]
    source = include.launch_description_source

    included = source.try_get_launch_description_without_context()
    assert included is not None, '被组合的 launch 文件无法在无上下文条件下解析'

    node_packages = [entity.node_package for entity in included.entities
                     if isinstance(entity, Node)]
    assert 'robot_state_publisher' in node_packages, (
        f'车体描述子系统应启动 robot_state_publisher，实际为: {node_packages}')

    # location 是公开的人类可读描述串，用来确认组合的就是 description 子系统
    assert 'description.launch.py' in source.location, (
        f'组合的应是 description 子系统，实际为: {source.location}')


def test_description_subsystem_file_exists():
    share_path = os.path.join(
        get_package_share_directory('warehouse_bringup'), 'launch', 'description.launch.py')
    assert os.path.exists(share_path), '被 include 的子 launch 文件必须真实存在'
