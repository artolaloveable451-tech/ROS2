#!/usr/bin/env bash
# 夹爪分指诊断：只起仿真 + 控制器（不起 MoveIt/感知），然后分指下命令。
#
# 为什么单独一个脚本：M6 台架要 2~3 分钟且会带起整条抓取链，
# 而这里只关心"命令 -> 两指行程"，多起一个节点都是噪声。

WS="${WS:-$HOME/ros2_ws}"
cd "$WS" || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null
source "$(dirname "$0")/lib_ros_checks.sh"

say() { echo "$@"; }

if ! ensure_no_stale_sim; then
  say "FAIL  有残留 Gazebo，无法开始"
  exit 1
fi

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_perception:=false start_moveit:=false use_sim_time:=true \
  gazebo_headless:=true spawn_x:=0.0 spawn_y:=0.0 spawn_yaw:=0.0 \
  > /tmp/gripper_probe_sim.log 2>&1 &
SIM_PID=$!
export CONTROLLER_LOG=/tmp/gripper_probe_sim.log
if ! wait_for_controllers 90; then
  say "FAIL  控制器未就绪"; report_controllers
  kill -INT -"$SIM_PID" 2>/dev/null
  exit 1
fi
say "控制器就绪，开始分指测命令"

python3 tools/gripper_probe.py
RC=$?

say "=== 关闭 ==="
kill -INT -"$SIM_PID" 2>/dev/null
sleep 4
pkill -f 'ign gazebo' 2>/dev/null
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f parameter_bridge 2>/dev/null
pkill -f robot_state_publisher 2>/dev/null
pkill -f base_driver 2>/dev/null
sleep 2
say "残留 ign gazebo: $(pgrep -fc 'ign gazebo' 2>/dev/null || echo 0)"
exit $RC
