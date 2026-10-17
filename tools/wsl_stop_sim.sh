#!/usr/bin/env bash
# 关掉 GUI 演示留下的整套栈（模式表与 tools/wsl_task_smoke.sh 的 cleanup_all 一致）。
#
# 为什么必须放进脚本文件：这些 pkill 模式如果写在内联 wsl 命令里，**调用它的 shell
# 自身命令行就含这些模式**，pkill 会把那个 shell 一起杀掉（实测 exit 15、命令中途夭折、
# 残留进程一个没死）。放进脚本后脚本的 cmdline 只有脚本名，不会自匹配。
set +u

PATTERNS=(
  task_manager_node
  grasp_action_server
  move_group
  nav2.launch.py
  nav2
  object_perception
  bringup.launch.py
  'ign gazebo'
  parameter_bridge
  robot_state_publisher
  base_driver
)

echo "--- 先 SIGINT（让 ros2 launch 有机会正常收尾）---"
for pat in "${PATTERNS[@]}"; do
  pkill -INT -f "$pat" 2>/dev/null
done
sleep 5
echo "--- 再补一刀 ---"
for pat in "${PATTERNS[@]}"; do
  pkill -f "$pat" 2>/dev/null
done
sleep 2
rm -f /dev/shm/fastrtps_*

REMAIN=$(pgrep -fc 'ign gazebo' 2>/dev/null)
echo "残留 ign gazebo 进程数: ${REMAIN:-0}"
echo "完成（若残留不为 0，可重复执行一次本脚本）"
