#!/usr/bin/env bash
# 底盘运动学逐项验证：前进 / 侧移 / 旋转分别是否真的发生。
#
# 为什么必须分开测：M8 实测发现机器人实际朝向 0°、而定位系统认为它转了 −85° ——
# 也就是说 odom（由轮速反推）**谎报**了运动。M4 的导航验收目标是从 (0,0) 直着开到 (3.9,0)，
# 既不需要转向也不需要侧移，所以这个缺陷一直没暴露。
# 逐项对照"Gazebo 真值 vs odom"就能定位到具体是哪个分量的映射错了。

WS="${WS:-$HOME/ros2_ws}"
cd "$WS" || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null
source "$(dirname "$0")/lib_ros_checks.sh"

say() { echo "$@"; }

# Gazebo 真值位姿（模型名 warehouse_robot，见 sim.launch.py 的 -name）
robot_truth() {
  timeout 12 ign topic -e -t /world/warehouse/pose/info -n 1 2>/dev/null \
    | awk '/name: "warehouse_robot"/{f=1} f && /x:|y:|z:|w:/{v[n++]=$2}
           f && n>=7{printf "x=%.3f y=%.3f yaw=%.1f°", v[0], v[1],
                     2*atan2(v[5], v[6])*57.29578; exit}'
}

# 之前这里只取 pose.pose.position，打印出来的第 3 个数是 position.z（恒为 0），
# 被误读成"odom 的 yaw 没变" —— 必须把 orientation 一起读出来算 yaw，否则无法判断
# "轮子转了但车体没转"（odom 谎报）这类缺陷。
odom_now() {
  timeout 10 ros2 topic echo --once /odom --field pose.pose 2>/dev/null \
    | awk '/^[[:space:]]+(x|y|z|w):/{v[n++]=$2}
           n>=7{printf "x=%.3f y=%.3f yaw=%.1f°", v[0], v[1], 2*atan2(v[5], v[6])*57.29578; exit}'
}

drive() {
  local lx="$1" ly="$2" az="$3" secs="$4"
  timeout $((secs + 3)) ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: $lx, y: $ly}, angular: {z: $az}}" >/dev/null 2>&1
  timeout 6 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1
  sleep 1
}

case_test() {
  local label="$1" lx="$2" ly="$3" az="$4" secs="$5"
  say ""
  say "--- $label（命令 linear.x=$lx linear.y=$ly angular.z=$az，持续 ${secs}s）---"
  say "   真值(前): $(robot_truth)   odom(前): $(odom_now)"
  drive "$lx" "$ly" "$az" "$secs"
  say "   真值(后): $(robot_truth)   odom(后): $(odom_now)"
}

if ! ensure_no_stale_sim; then
  say "FAIL  有残留 Gazebo，无法开始"
  exit 1
fi

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_perception:=false use_sim_time:=true gazebo_headless:=true \
  spawn_x:=0.0 spawn_y:=0.0 spawn_yaw:=0.0 > /tmp/motion_sim.log 2>&1 &
SIM_PID=$!
# 控制器门读这份日志（spawner 的 "Configured and activated" 是硬事实），不走 ros2 CLI。
export CONTROLLER_LOG=/tmp/motion_sim.log
if ! wait_for_controllers 90; then
  say "FAIL  控制器未就绪"; report_controllers; kill -INT -"$SIM_PID" 2>/dev/null; exit 1
fi
say "控制器就绪；开始逐项测试（每项都从当前位姿继续，读数只看增量）"

case_test "① 纯前进" 0.20 0.0 0.0 2
case_test "② 纯旋转（原地转）" 0.0 0.0 0.5 2
case_test "③ 纯侧移（麦轮特征动作）" 0.0 0.20 0.0 2
case_test "④ 前进+旋转" 0.20 0.0 0.5 2

say ""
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
