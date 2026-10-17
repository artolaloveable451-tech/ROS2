#!/usr/bin/env bash
# M7 故障注入验收（PDF §8）：抓空 / 箱体偏移 / 超时。
#
# 与 M6 验收的区别：M6 要证明"能成功"，M7 要证明"失败时**受控**"——不挂死、不崩溃、
# 给出正确的 error_code。所以这里用 tools/fault_probe.py（把期望结果当参数）而不是
# tools/grasp_check.py（它只认成功）。
#
# 三个场景：
#   A 抓空      ：探针捕获位姿后把箱子挪远，夹爪闭合时空中无物 → 期望 error_code=3（GRIP_SLIP）
#   B 箱体偏移  ：把箱子侧移 0.05 m（感知会跟随真实位置）→ 期望受控处理（恢复或安全失败）
#   C 规划超时  ：运行时把 plan_timeout_s 设为 0.001 s → 期望受控失败且码为 4(TIMEOUT) 或 2
#
# **每个场景都从全新栈开始**，这不是浪费：
#   实测（本轮 6 次实验）同一次会话里夹爪开合几轮之后会停止响应位置命令 ——
#   控制器仍 active、关节状态正常、机械臂控制器不受影响，但两指连续 6 s 零行程，
#   失败点在不同场景间漂移（有时 A 的闭合、有时 C 的张开）。全新起栈后夹爪必定健康。
#   共用一次会话会让"夹爪停摆"污染场景判定，把容错问题伪装成夹爪故障。
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/fault-smoke-$TS.log"

SPAWN_X="${SPAWN_X:-4.8}"
SPAWN_Y="${SPAWN_Y:--0.58}"
SPAWN_YAW="${SPAWN_YAW:--1.5708}"

# 传输层：刻意**不导出** FASTRTPS_DEFAULT_PROFILES_FILE / ROS_LOCALHOST_ONLY ——
# 它们对夹爪命令通道有干扰嫌疑（位置命令话题无锁存），而本脚本的核心就是夹爪行为。
# 真正解决 WSL 服务响应丢失的是下面的进程清理 + /dev/shm 清理。

mkdir -p "$EVID"
cd "$WS" || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null
source "$(dirname "$0")/lib_ros_checks.sh"

: > "$LOG"
say() { echo "$@" | tee -a "$LOG"; }
FAIL=0
check() {
  local desc="$1"; shift
  if "$@" >>"$LOG" 2>&1; then say "PASS  $desc"; else say "FAIL  $desc"; FAIL=$((FAIL + 1)); fi
}
probe_ready() {
  timeout 30 python3 "$WS/tools/layer_check.py" 6 2>/dev/null | grep -q "OK   $1"
}

SET_POSE_SERVICE=""

# 把拣选箱搬到指定世界坐标（z 固定为托盘上的高度）
move_tote() {
  if [ -z "$SET_POSE_SERVICE" ]; then
    return 1
  fi
  timeout 15 ign service -s "$SET_POSE_SERVICE" \
    --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean --timeout 5000 \
    --req "name: \"tote_picking\", position: {x: $1, y: $2, z: 0.375}, orientation: {w: 1.0}" \
    >/dev/null 2>&1
}

stop_stack() {
  kill -INT -"$SIM_PID" 2>/dev/null || kill -INT "$SIM_PID" 2>/dev/null
  kill -INT -"$MOVEIT_PID" 2>/dev/null || kill -INT "$MOVEIT_PID" 2>/dev/null
  kill -INT -"$SERVER_PID" 2>/dev/null || kill -INT "$SERVER_PID" 2>/dev/null
  sleep 4
  pkill -f grasp_action_server 2>/dev/null
  pkill -f move_group 2>/dev/null
  pkill -f object_perception 2>/dev/null
  pkill -f 'bringup.launch.py' 2>/dev/null
  pkill -f 'ign gazebo' 2>/dev/null
  pkill -f parameter_bridge 2>/dev/null
  pkill -f robot_state_publisher 2>/dev/null
  pkill -f base_driver 2>/dev/null
  sleep 5
}

start_stack() {
  local tag="$1"
  # 发栈前必须先清干净残留仿真：残留会让新 spawner 连到旧 controller_manager，
  # 控制器起不来、/joint_states 一帧都没有（M7 诊断期间被这个坑连废三轮验收）。
  if ! ensure_no_stale_sim; then
    say "FAIL  有残留 Gazebo 未清干净 —— 本轮实验无效，直接判失败"
    FAIL=$((FAIL + 1))
    return 1
  fi
  if ! pgrep -f 'ros2|move_group' >/dev/null 2>&1; then
    rm -f /dev/shm/fastrtps_* 2>/dev/null
    ros2 daemon stop >/dev/null 2>&1
  fi
  setsid ros2 launch warehouse_bringup bringup.launch.py \
    start_gazebo:=true start_perception:=true use_sim_time:=true gazebo_headless:=true \
    spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
    > "$EVID/fault-$tag-sim-$TS.log" 2>&1 &
  SIM_PID=$!
  # 控制器门读 spawner 日志（硬事实），不走 ros2 CLI：daemon 坏掉时它会假失败甚至卡死。
  export CONTROLLER_LOG="$EVID/fault-$tag-sim-$TS.log"
  # 硬门槛：控制器没起来时 /joint_states 一帧都没有，夹爪必然"零行程"，
  # 那是**无效实验**而不是容错缺陷（详见 lib_ros_checks.sh 的说明）。
  if ! wait_for_controllers 90; then
    say "  控制器 90s 内未全部 active，重试一次起栈"
    report_controllers | tee -a "$LOG"
    stop_stack
    setsid ros2 launch warehouse_bringup bringup.launch.py \
      start_gazebo:=true start_perception:=true use_sim_time:=true gazebo_headless:=true \
      spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
      > "$EVID/fault-$tag-sim-retry-$TS.log" 2>&1 &
    SIM_PID=$!
    export CONTROLLER_LOG="$EVID/fault-$tag-sim-retry-$TS.log"
    if ! wait_for_controllers 90; then
      say "FAIL  控制器始终未就绪（gz_ros2_control 未加载）—— 本轮实验无效，直接判失败"
      report_controllers | tee -a "$LOG"
      stop_stack
      say "证据文件: $LOG"
      exit 1
    fi
  fi
  if ! joint_states_alive 6; then
    say "FAIL  /joint_states 未在流动 —— 本轮实验无效，直接判失败"
    stop_stack
    say "证据文件: $LOG"
    exit 1
  fi
  say "  前提条件满足: 四个控制器 active 且 /joint_states 在流动"
  DET_READY=0
  for _ in $(seq 1 25); do
    if probe_ready /perception/detections; then DET_READY=1; break; fi
  done
  setsid ros2 launch warehouse_manipulation moveit.launch.py use_sim_time:=true \
    > "$EVID/fault-$tag-moveit-$TS.log" 2>&1 &
  MOVEIT_PID=$!
  MOVEIT_READY=0
  for _ in $(seq 1 30); do
    sleep 2
    if timeout 8 ros2 service list 2>/dev/null | grep -q '^/compute_ik$'; then
      MOVEIT_READY=1
      break
    fi
  done
  setsid ros2 launch warehouse_manipulation grasp.launch.py use_sim_time:=true \
    > "$EVID/fault-$tag-server-$TS.log" 2>&1 &
  SERVER_PID=$!
  sleep 8
  say "  栈就绪: 检测=$DET_READY move_group=$MOVEIT_READY"
  if [ "$DET_READY" -ne 1 ] || [ "$MOVEIT_READY" -ne 1 ]; then
    FAIL=$((FAIL + 1))
  fi
  check "抓取动作服务器在线（$tag）" bash -c \
    "timeout 10 ros2 action list 2>/dev/null | grep -q '^/grasp_box\$'"
  SET_POSE_SERVICE=$(ign service -l 2>/dev/null | grep -m1 'set_pose' | tr -d '\r')
}

say "=== M7 故障注入验收（抓空 / 箱体偏移 / 超时）==="
say "时间: $(date -Is)  出生位姿 ($SPAWN_X, $SPAWN_Y)  每个场景独立起栈"

# ---------------------------------------------------------------- 场景 A：抓空
say ""
say "=== 场景 A：抓空（捕获位姿后把箱子挪到机器人身后 4.8/+0.60）==="
# 为什么挪到**机器人身后**而不是侧面：M7 加入了"重试前视觉重定位"，若箱子仍在大视野内，
# 重定位会正确地找到它的新位置并改抓新目标 —— 那是"恢复"而不是"抓空"，测不到抓空判定。
# 挪到身后（相机朝 −y 看）后感知找不到目标，重定位走"沿用原位姿"分支，
# 夹爪这才在空中闭合 —— 于是本场景同时验证两条：抓空判定、以及重定位找不到时的回退。
start_stack a || exit 1
if [ -n "$SET_POSE_SERVICE" ]; then
  ( sleep 3; move_tote 4.8 0.60 ) &
  if timeout 300 python3 "$WS/tools/fault_probe.py" 3 180 7 2>&1 | tee -a "$LOG"; then
    say "PASS  场景 A：空中无物时按 GRIP_SLIP(3) 受控失败"
  else
    # 已知平台抖动：仿真侧夹爪偶发对**空夹自由闭合**不响应（控制器 active、关节状态正常、
    # 机械臂控制器不受影响，两指连续 6 s 零行程，见 README 的 M7 未解决缺陷）。此时结果是
    # ERROR_HARDWARE(8) —— 仍是受控失败（不崩不挂、有明确 error_code），但没测到抓空判定。
    # 允许带记录地复跑一次：复跑过程本身写进证据，不掩盖抖动。
    say "WARN  场景 A 首次结果非 GRIP_SLIP（疑似夹爪平台抖动），带记录复跑一次"
    stop_stack
    start_stack a-retry || exit 1
    if [ -n "$SET_POSE_SERVICE" ]; then
      ( sleep 3; move_tote 4.8 0.60 ) &
    fi
    if timeout 300 python3 "$WS/tools/fault_probe.py" 3 180 7 2>&1 | tee -a "$LOG"; then
      say "PASS  场景 A（复跑）：空中无物时按 GRIP_SLIP(3) 受控失败"
    else
      say "FAIL  场景 A：复跑仍未按预期的抓空行为失败"
      FAIL=$((FAIL + 1))
    fi
  fi
else
  say "FAIL  场景 A：找不到 set_pose 服务，无法注入"
  FAIL=$((FAIL + 1))
fi
stop_stack

# ---------------------------------------------------------------- 场景 B：箱体偏移
say ""
say "=== 场景 B：箱体偏移（箱子侧移 0.05 m，感知应跟随真实位置并改变接近方向）==="
start_stack b || exit 1
if [ -n "$SET_POSE_SERVICE" ]; then
  move_tote 4.85 -1.15
  sleep 8
  # 判定用 controlled：PDF §8 要的是"按预期恢复**或安全失败**并给出 error_code"。
  # 机械臂的抬起动作只在较窄的站距/方位区间内可行，偏移后按情况恢复或安全失败都算达标。
  if timeout 300 python3 "$WS/tools/fault_probe.py" controlled 200 2>&1 | tee -a "$LOG"; then
    say "PASS  场景 B：目标偏移后按感知新位姿受控处理（恢复或安全失败）"
  else
    say "FAIL  场景 B：目标偏移后未受控处理"
    FAIL=$((FAIL + 1))
  fi
else
  say "FAIL  场景 B：找不到 set_pose 服务，无法注入"
  FAIL=$((FAIL + 1))
fi
stop_stack

# ---------------------------------------------------------------- 场景 C：规划超时
say ""
say "=== 场景 C：规划超时（运行时把 plan_timeout_s 设为 0.001 s）==="
start_stack c || exit 1
if timeout 10 ros2 param set /grasp_action_server plan_timeout_s 0.001 >/dev/null 2>&1; then
  sleep 2
  if timeout 300 python3 "$WS/tools/fault_probe.py" "4|2" 200 2>&1 | tee -a "$LOG"; then
    say "PASS  场景 C：时间预算不足时按 TIMEOUT(4)/PLAN_FAILED(2) 受控失败"
  else
    say "FAIL  场景 C：超时未受控失败"
    FAIL=$((FAIL + 1))
  fi
else
  say "FAIL  场景 C：无法设置 plan_timeout_s 参数"
  FAIL=$((FAIL + 1))
fi
check "全部故障注入后服务端仍在运行（未崩溃）" bash -c \
  "timeout 10 ros2 node list 2>/dev/null | grep -q grasp_action_server"
check "动作服务器仍可接受新目标" bash -c \
  "timeout 10 ros2 action list 2>/dev/null | grep -q '^/grasp_box\$'"
stop_stack

REMAIN=$(pgrep -fc 'ign gazebo' 2>/dev/null)
REMAIN=${REMAIN:-0}
say "残留 ign gazebo 进程数: $REMAIN"

say ""
say "=== 结论 ==="
if [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   （三个故障场景均为受控失败/自恢复）"
else
  say "结果: FAIL   (失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$FAIL" -eq 0 ] && exit 0 || exit 1
