#!/usr/bin/env bash
# M0-M5 全栈合并验收：**一条 launch** 同时拉起 仿真 + Nav2 + 视觉感知，验证它们能共存并协同。
#
# 为什么需要这一步：前面每个里程碑都是单独验收的（M3 仿真、M4 导航、M5 感知各自起自己的 launch）。
# 真实系统是"一条命令起全部"，而"单独能跑、合起来打架"（话题冲突、TF 双发布者、资源争抢）是最常见的问题。
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/stack-smoke-$TS.log"
LAUNCH_LOG="$EVID/stack-launch-$TS.log"
READY_WAIT="${STACK_READY_WAIT:-120}"
GOAL_X="${GOAL_X:-3.0}"
GOAL_Y="${GOAL_Y:-0.4}"
SPAWN_X="${SPAWN_X:-4.8}"
SPAWN_Y="${SPAWN_Y:-0.4}"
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

say "=== M0-M5 全栈合并验收 ==="
say "时间: $(date -Is)  一条 launch: start_gazebo + start_nav2 + start_perception"

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_nav2:=true start_perception:=true \
  use_sim_time:=true gazebo_headless:=true \
  spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
  > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
say "已启动单条 bringup（pid=$LAUNCH_PID），最长等待 ${READY_WAIT}s"

NAV_READY=0
for _ in $(seq 1 "$READY_WAIT"); do
  sleep 3
  if timeout 8 ros2 lifecycle get /controller_server 2>/dev/null | grep -qE '^[[:space:]]*active' \
     && timeout 8 ros2 lifecycle get /amcl 2>/dev/null | grep -qE '^[[:space:]]*active' \
     && timeout 8 ros2 topic hz /perception/detections 2>/dev/null | grep -qm1 'average rate'; then
    NAV_READY=1
    break
  fi
done
say "STACK_READY=$NAV_READY"
if [ "$NAV_READY" -ne 1 ]; then
  say "--- launch 输出（最后 30 行）---"
  tail -n 30 "$LAUNCH_LOG" | tee -a "$LOG"
fi

say "--- 节点清单 ---"
ros2 node list 2>&1 | tee -a "$LOG"

check "仿真在跑（/clock 有数据）" bash -c \
  "timeout 10 ros2 topic hz /clock 2>/dev/null | grep -qm1 'average rate'"
check "底盘里程计在跑（/odom 有数据）" bash -c \
  "timeout 10 ros2 topic hz /odom 2>/dev/null | grep -qm1 'average rate'"
check "关节状态在跑（控制器已绑定）" bash -c \
  "timeout 10 ros2 topic hz /joint_states 2>/dev/null | grep -qm1 'average rate'"
check "相机在出图" bash -c \
  "timeout 12 ros2 topic hz /camera/color/image_raw 2>/dev/null | grep -qm1 'average rate'"
check "视觉检测在出数（与仿真/Nav2 共存）" bash -c \
  "timeout 12 ros2 topic hz /perception/detections 2>/dev/null | grep -qm1 'average rate'"
check "Nav2 amcl 处于 active" bash -c \
  "timeout 8 ros2 lifecycle get /amcl | grep -qE '^[[:space:]]*active'"
check "Nav2 bt_navigator 处于 active" bash -c \
  "timeout 8 ros2 lifecycle get /bt_navigator | grep -qE '^[[:space:]]*active'"
check "TF: map -> base_footprint 可解析" bash -c \
  "timeout 15 ros2 run tf2_ros tf2_echo map base_footprint | grep -q Translation"

say "--- 抓一条检测（确认感知在整栈下仍有效）---"
timeout 15 ros2 topic echo --once /perception/detections > "$EVID/stack-detect-$TS.log" 2>&1
grep -E 'label:|confidence:|pose_valid:|distance_m:' "$EVID/stack-detect-$TS.log" | head -4 | tee -a "$LOG"
check "整栈下检测位姿有效" bash -c "grep -q 'pose_valid: true' '$EVID/stack-detect-$TS.log'"

say "--- 整栈下送导航目标 ($GOAL_X, $GOAL_Y) ---"
timeout 240 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: $GOAL_X, y: $GOAL_Y, z: 0.0}, \
   orientation: {w: 1.0}}}}" > "$EVID/stack-goal-$TS.log" 2>&1
tail -n 3 "$EVID/stack-goal-$TS.log" | tee -a "$LOG"
check "整栈下导航成功" bash -c \
  "grep -q 'Goal finished with status: SUCCEEDED' '$EVID/stack-goal-$TS.log'"

say "--- 关闭 ---"
kill -INT -"$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null
sleep 5
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f 'perception.launch.py' 2>/dev/null
pkill -f object_perception 2>/dev/null
pkill -f nav2 2>/dev/null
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
if [ "$NAV_READY" -eq 1 ] && [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   (失败项=$FAIL)"
else
  say "结果: FAIL   (STACK_READY=$NAV_READY 失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$NAV_READY" -eq 1 ] && [ "$FAIL" -eq 0 ] && exit 0 || exit 1
