#!/usr/bin/env bash
# 验收脚本共用的"前提条件"检查。
#
# 为什么需要单独一个库：M7 诊断期间踩到两次**无效实验** ——
#   1) 负载下 gz_ros2_control 的控制器 spawner 反复报
#      "Could not contact service /controller_manager/list_controllers"，四个控制器始终
#      没加载，`/joint_states` 一帧都没有，于是"夹爪零行程"被当成容错缺陷；
#   2) 空闲对照实验因此整轮作废（结论不可用）。
# 任何抓取/导航类验收都依赖"控制器真的在跑"。把它前置成硬门槛，能立刻消灭这一类假象：
# 起栈后先确认控制器 active 且 /joint_states 在流动，不满足就判"本轮无效"而不是继续跑。
#
# 用法：在验收脚本里 `source "$(dirname "$0")/lib_ros_checks.sh"` 后调用这两个函数。

# 杀掉残留的 Gazebo 服务端并**等到真的没有为止**。返回 0 = 已清干净。
#
# 为什么必须做（M7 诊断期间最坑的一次）：残留的 ign gazebo 会让**新**启动的 spawner
# 连到**旧** controller_manager，报
#   Controller 'gripper_controller' can not be configured from 'active' state.
#   A controller named 'wheel_velocity_controller' was already loaded...
# 于是控制器起不来、/joint_states 一帧都没有，现象酷似"平台不稳定/负载太高"，
# 实际是我自己的脚本没清干净 —— 实测一个 pid 5305 的旧仿真把后续三轮验收全部废掉，
# 还让我错误地把结论写成"栈在负载下不保证起得来"。发栈前必须先清。
ensure_no_stale_sim() {
  local waited=0
  pkill -f 'ign gazebo' 2>/dev/null
  sleep 2
  while pgrep -f 'ign gazebo' >/dev/null 2>&1 && [ "$waited" -lt 20 ]; do
    pkill -9 -f 'ign gazebo' 2>/dev/null
    sleep 1
    waited=$((waited + 1))
  done
  local remain
  remain=$(pgrep -fc 'ign gazebo' 2>/dev/null)
  remain=${remain:-0}
  if [ "$remain" -ne 0 ]; then
    echo "警告: 仍有 $remain 个 ign gazebo 残留，未能清干净" >&2
    return 1
  fi
  return 0
}

# 等待四个控制器全部 active。返回 0 = 就绪。
# 注意 `ros2 control list_controllers` 的输出带 ANSI 颜色码，所以用 `名字.*active` 匹配。
wait_for_controllers() {
  local timeout_s="${1:-90}"
  local deadline
  local last_states=""
  local attempts=0
  deadline=$(( $(date +%s) + timeout_s ))
  while [ "$(date +%s)" -lt "$deadline" ]; do
    attempts=$((attempts + 1))
    last_states=$(timeout 10 ros2 control list_controllers 2>&1)
    if echo "$last_states" | grep -qE 'joint_state_broadcaster.*active' \
       && echo "$last_states" | grep -qE 'gripper_controller.*active' \
       && echo "$last_states" | grep -qE 'arm_controller.*active' \
       && echo "$last_states" | grep -qE 'wheel_velocity_controller.*active'; then
      return 0
    fi
    sleep 2
  done
  # 失败时把**门看到的原始输出**留下来：否则只能靠猜（本轮就吃过这个亏 ——
  # 控制器日志显示四个全部 active，门却说没就绪，而失败分支没打印它看到了什么）。
  echo "wait_for_controllers 失败: 探测 ${attempts} 次、共 ${timeout_s}s；最后一次输出如下" >&2
  echo "$last_states" | sed 's/\x1b\[[0-9;]*m//g' >&2
  return 1
}

# 打印控制器状态（失败时用于留证）
report_controllers() {
  timeout 10 ros2 control list_controllers 2>/dev/null | sed 's/\x1b\[[0-9;]*m//g' | head -8
}

# /joint_states 是否在流动（**真实订阅者**侧统计，不用 ros2 topic hz —— 本机会假阴性）
joint_states_alive() {
  local window_s="${1:-6}"
  timeout 30 python3 "$(dirname "${BASH_SOURCE[0]}")/layer_check.py" "$window_s" 2>/dev/null \
    | grep -q 'OK   /joint_states'
}
