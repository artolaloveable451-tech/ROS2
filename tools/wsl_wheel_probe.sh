#!/usr/bin/env bash
# 轮级运动学探针的启动器：起一个干净仿真，跑 wheel_probe.py，再收摊。
#
# 与 wsl_motion_probe.sh 的分工：那边只用 ros2 topic pub 打一次命令、只看最终位姿，
# CLI 启动延迟会污染计时；这边用 rclpy 直接发命令，并同时抓下发的命令数组与关节反馈，
# 用来区分"命令没送到"和"命令送到了但车体不转"（M8 送达段卡死时是后者还是前者，必须靠它）。

WS="${WS:-$HOME/ros2_ws}"
cd "$WS" || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null
source "$(dirname "$0")/lib_ros_checks.sh"

if ! ensure_no_stale_sim; then
  echo "FAIL  有残留 Gazebo，无法开始"
  exit 1
fi

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_perception:=false use_sim_time:=true gazebo_headless:=true \
  spawn_x:=0.0 spawn_y:=0.0 spawn_yaw:=0.0 > /tmp/wheel_sim.log 2>&1 &
SIM_PID=$!
export CONTROLLER_LOG=/tmp/wheel_sim.log
if ! wait_for_controllers 90; then
  echo "FAIL  控制器未就绪"
  report_controllers
  kill -INT -"$SIM_PID" 2>/dev/null
  exit 1
fi
echo "控制器就绪，开始轮级探针"
python3 "$(dirname "$0")/wheel_probe.py"
RC=$?

echo ""
echo "=== 关闭 ==="
kill -INT -"$SIM_PID" 2>/dev/null
sleep 4
pkill -f 'ign gazebo' 2>/dev/null
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f parameter_bridge 2>/dev/null
pkill -f robot_state_publisher 2>/dev/null
pkill -f base_driver 2>/dev/null
sleep 2
echo "残留 ign gazebo: $(pgrep -fc 'ign gazebo' 2>/dev/null || echo 0)"
exit $RC
