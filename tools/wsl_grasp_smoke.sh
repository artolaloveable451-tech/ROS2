#!/usr/bin/env bash
# M6 抓取运行期验收：仿真 + 感知 + MoveIt + 抓取动作服务器，跑一次真实抓取。
#
# 启动顺序有讲究（都是踩出来的）：
#   1) 仿真（机器人面向 A3 货架）——它同时拉起 robot_state_publisher 与四轮/机械臂控制器
#   2) 感知节点——需要相机与 TF 就绪
#   3) move_group——需要机器人描述与关节状态
#   4) 抓取动作服务器——它构造 MoveGroupInterface，必须等 move_group 在位
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/grasp-smoke-$TS.log"
SIM_LOG="$EVID/grasp-sim-$TS.log"
MOVEIT_LOG="$EVID/grasp-moveit-$TS.log"
SERVER_LOG="$EVID/grasp-server-$TS.log"

SPAWN_X="${SPAWN_X:-4.8}"
SPAWN_Y="${SPAWN_Y:--0.85}"
SPAWN_YAW="${SPAWN_YAW:--1.5708}"

mkdir -p "$EVID"
cd "$WS" || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null

: > "$LOG"
say() { echo "$@" | tee -a "$LOG"; }
FAIL=0
check() {
  local desc="$1"; shift
  if "$@" >>"$LOG" 2>&1; then say "PASS  $desc"; else say "FAIL  $desc"; FAIL=$((FAIL + 1)); fi
}

say "=== M6 抓取运行期验收 ==="
say "时间: $(date -Is)  出生位姿 ($SPAWN_X, $SPAWN_Y, yaw=$SPAWN_YAW)"

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_perception:=true use_sim_time:=true gazebo_headless:=true \
  spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
  > "$SIM_LOG" 2>&1 &
SIM_PID=$!
say "1) 仿真 + 感知已启动（pid=$SIM_PID）"

CAM_READY=0
for _ in $(seq 1 40); do
  sleep 2
  if timeout 8 ros2 topic hz /camera/color/image_raw 2>/dev/null | grep -qm1 'average rate'; then
    CAM_READY=1
    break
  fi
done
say "   相机就绪=$CAM_READY"
if [ "$CAM_READY" -ne 1 ]; then
  say "--- 相机没出图，先看仿真侧日志 ---"
  tail -n 15 "$SIM_LOG" | tee -a "$LOG"
fi
DET_READY=0
for _ in $(seq 1 60); do
  sleep 2
  if timeout 8 ros2 topic hz /perception/detections 2>/dev/null | grep -qm1 'average rate'; then
    DET_READY=1
    break
  fi
done
say "   检测就绪=$DET_READY"

setsid ros2 launch warehouse_manipulation moveit.launch.py use_sim_time:=true \
  > "$MOVEIT_LOG" 2>&1 &
MOVEIT_PID=$!
say "2) move_group 已启动（pid=$MOVEIT_PID），等待其服务就绪"

MOVEIT_READY=0
for _ in $(seq 1 40); do
  sleep 2
  if timeout 8 ros2 service list 2>/dev/null | grep -q '^/compute_ik$'; then
    MOVEIT_READY=1
    break
  fi
done
say "   move_group 就绪=$MOVEIT_READY"

setsid ros2 launch warehouse_manipulation grasp.launch.py use_sim_time:=true \
  > "$SERVER_LOG" 2>&1 &
SERVER_PID=$!
say "3) 抓取动作服务器已启动（pid=$SERVER_PID）"
sleep 8

check "抓取动作服务器在线" bash -c "timeout 10 ros2 action list 2>/dev/null | grep -q '^/grasp_box$'"
check "move_group 提供 /compute_ik" bash -c "ros2 service list 2>/dev/null | grep -q '^/compute_ik$'"
check "臂控制器在跑（/joint_states 有数据）" bash -c \
  "timeout 10 ros2 topic hz /joint_states 2>/dev/null | grep -qm1 'average rate'"

say "4) 运行抓取客户端（感知位姿 -> GraspBox）"
if python3 "$WS/tools/grasp_check.py" 90 2>&1 | tee -a "$LOG"; then
  say "PASS  抓取客户端全流程通过"
else
  say "FAIL  抓取客户端未通过"
  FAIL=$((FAIL + 1))
  say "--- 抓取节点日志尾部 ---"
  tail -n 15 "$SERVER_LOG" | tee -a "$LOG"
fi

say "--- 关闭 ---"
kill -INT -"$SERVER_PID" 2>/dev/null || kill -INT "$SERVER_PID" 2>/dev/null
kill -INT -"$MOVEIT_PID" 2>/dev/null || kill -INT "$MOVEIT_PID" 2>/dev/null
kill -INT -"$SIM_PID" 2>/dev/null || kill -INT "$SIM_PID" 2>/dev/null
sleep 5
pkill -f grasp_action_server 2>/dev/null
pkill -f move_group 2>/dev/null
pkill -f 'perception.launch.py' 2>/dev/null
pkill -f object_perception 2>/dev/null
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f 'ign gazebo' 2>/dev/null
pkill -f parameter_bridge 2>/dev/null
pkill -f robot_state_publisher 2>/dev/null
pkill -f base_driver 2>/dev/null
sleep 2
REMAIN=$(pgrep -fc 'ign gazebo' 2>/dev/null)
REMAIN=${REMAIN:-0}
say "残留 ign gazebo 进程数: $REMAIN"

say ""
say "=== 结论 ==="
if [ "$DET_READY" -eq 1 ] && [ "$MOVEIT_READY" -eq 1 ] && [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   (失败项=$FAIL)"
else
  say "结果: FAIL   (检测=$DET_READY move_group=$MOVEIT_READY 失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$DET_READY" -eq 1 ] && [ "$MOVEIT_READY" -eq 1 ] && [ "$FAIL" -eq 0 ] && exit 0 || exit 1
