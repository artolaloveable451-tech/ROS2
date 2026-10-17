#!/usr/bin/env python3
"""Wait for a service or an action server to appear, without the ros2 CLI daemon."""

# 为什么不用 `ros2 service list` / `ros2 action info`：两者都走 ros2 daemon，而本机 daemon
# 会坏（xmlrpc.client.Fault: <class 'RuntimeError'>:!rclpy.ok()），M8 复验时抓取动作服务器
# **明明在线**却被判 FAIL（白多一个失败项），`ros2 control list_controllers` 也这样骗过一次
# （4 个控制器其实都已 active，却被报成"90s 内未全部 active"）。
# 这里只用 DDS 图查询，与 daemon 无关；动作服务器按 <action>/_action/send_goal 服务名判断，
# **不**用 ActionClient.wait_for_server()（那是按名字 + 类型匹配的，类型写死就永远看不到别人）。
#
# 用法: python3 tools/endpoint_check.py service /wms/submit_task [timeout_s]
#       python3 tools/endpoint_check.py action /grasp_box [timeout_s]

import sys
import time

import rclpy
from rclpy.node import Node

KINDS = ('service', 'action')
DEFAULT_TIMEOUT_S = 20.0
POLL_S = 0.5


def service_present(node: Node, name: str) -> bool:
    """Return True when the service name shows up in the local DDS graph."""
    return any(entry[0] == name for entry in node.get_service_names_and_types())


def action_present(node: Node, name: str) -> bool:
    """
    Return True when the action server's send_goal service is in the DDS graph.

    为什么不用 ActionClient.wait_for_server() 按动作名判断：DDS 匹配是**按名字 + 类型**的，
    客户端类型不匹配就永远看不到服务器。2026-10-14 那轮验收里，smoke 脚本用
    `endpoint_check.py action /navigate_to_pose 5`（客户端类型写死成 GraspBox）连等 60 轮、
    每轮都 DEAD（而 `ros2 action list` 明明列得出来），白烧了 9 分钟就绪时间。rclpy 也没有
    rclcpp 的 Node.get_action_names_and_types()，所以按动作自带的 send_goal 服务名判断最可靠
    —— `<动作名>/_action/send_goal` 是 ROS 2 动作的固定命名。
    """
    target = name.rstrip('/') + '/_action/send_goal'
    return any(entry[0] == target for entry in node.get_service_names_and_types())


def main() -> int:
    """Poll the requested endpoint; return 0 when found, 1 on timeout, 2 on misuse."""
    if len(sys.argv) < 3 or sys.argv[1] not in KINDS:
        print(__doc__)
        return 2
    kind, name = sys.argv[1], sys.argv[2]
    timeout_s = float(sys.argv[3]) if len(sys.argv) > 3 else DEFAULT_TIMEOUT_S

    rclpy.init()
    node = Node('endpoint_check')
    deadline = time.monotonic() + timeout_s
    found = False
    probe = action_present if kind == 'action' else service_present
    while not found and time.monotonic() < deadline and rclpy.ok():
        found = probe(node, name)
        if not found:
            time.sleep(POLL_S)
    node.destroy_node()
    rclpy.shutdown()

    if found:
        print(f'OK   {kind} {name} 在线')
        return 0
    print(f'DEAD {kind} {name} 在 {timeout_s:.0f}s 内没有出现')
    return 1


if __name__ == '__main__':
    sys.exit(main())
