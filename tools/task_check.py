#!/usr/bin/env python3
"""Submit one WMS FETCH task and follow /task_manager/state until it settles."""

# 为什么单独写一个探针而不是 `ros2 service call` + `ros2 topic echo`：
#   1) 服务调用与状态跟踪必须**同时**进行（调用返回时状态可能已经推进过若干步）；
#   2) 要按状态机语义判定结果 —— 只有 DONE 算成功，FAILED/CANCELLED 要带出 error_code 与 detail；
#   3) 要能打印**完整的状态迁移序列**，那是 M8 验收的核心证据（不能只看最后一句 success）。
#
# 用法: task_check.py <source_shelf> <dest_station> [box_label] [超时秒]
#   例: task_check.py A3 packing_station blue_tote 420

import sys
import time

import rclpy
from rclpy.node import Node

from warehouse_msgs.msg import TaskState
from warehouse_msgs.srv import SubmitTask

TERMINAL = ('DONE', 'FAILED', 'CANCELLED')


class TaskCheck(Node):
    """Submit a FETCH command and record the task state transitions."""

    def __init__(self) -> None:
        super().__init__('task_check')
        self.states = []
        self.task_id = ''
        self.create_subscription(TaskState, '/task_manager/state', self._on_state, 10)
        self.client = self.create_client(SubmitTask, '/wms/submit_task')

    def _on_state(self, message: TaskState) -> None:
        if self.task_id and message.task_id and message.task_id != self.task_id:
            return
        entry = (message.state, message.detail)
        if not self.states or self.states[-1] != entry:
            self.states.append(entry)
            print(f'  状态: {message.state:16s} progress={message.progress:.2f} {message.detail}')

    @property
    def last_state(self) -> str:
        """Return the most recent state name, or an empty string."""
        return self.states[-1][0] if self.states else ''


def main() -> int:
    """Entry point: submit the task, follow the state, and judge the outcome."""
    source = sys.argv[1] if len(sys.argv) > 1 else 'A3'
    dest = sys.argv[2] if len(sys.argv) > 2 else 'packing_station'
    label = sys.argv[3] if len(sys.argv) > 3 else 'blue_tote'
    timeout_s = float(sys.argv[4]) if len(sys.argv) > 4 else 420.0

    rclpy.init()
    node = TaskCheck()
    if not node.client.wait_for_service(timeout_sec=30.0):
        print('FAIL  /wms/submit_task 不可用（task_manager 没起来？）')
        return 1

    request = SubmitTask.Request()
    request.command = 'FETCH'
    request.source_shelf = source
    request.dest_station = dest
    request.box_label = label
    future = node.client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
    response = future.result()
    if response is None:
        print('FAIL  提交任务无响应')
        return 1
    print(f'受理结果: accepted={response.accepted} task_id={response.task_id} '
          f'message="{response.message}"')
    if not response.accepted:
        return 1
    node.task_id = response.task_id

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.last_state in TERMINAL:
            break

    print(f'--- 状态迁移序列 ({len(node.states)} 步) ---')
    print('  ' + ' -> '.join(state for state, _detail in node.states))
    final = node.last_state
    if final == 'DONE':
        print('PASS  任务端到端完成（状态机走到 DONE）')
        return 0
    if final in TERMINAL:
        print(f'FAIL  任务以 {final} 结束：{node.states[-1][1]}')
        return 1
    print(f'FAIL  {timeout_s:.0f}s 内未到达终态（最后状态 {final or "无"}）')
    return 1


if __name__ == '__main__':
    sys.exit(main())
