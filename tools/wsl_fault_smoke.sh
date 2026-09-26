#!/usr/bin/env bash
# M7 故障注入验收（PDF §8）：抓空 / 箱体偏移 / 超时。
#
# 与 M6 验收的区别：M6 要证明"能成功"，M7 要证明"失败时**受控**"——不挂死、不崩溃、
# 给出正确的 error_code。所以这里用 tools/fault_probe.py（把期望结果当参数）而不是
# tools/grasp_check.py（它只认成功）。
#
# 三个场景：
#   A 抓空      ：探针捕获位姿后把箱子挪远，夹爪闭合时空中无物 → 期望 error_code=3（GRIP_SLIP）
#   B 箱体偏移  ：把箱子挪近 0.06 m（感知会跟随真实位置）→ 期望仍然抓取成功（链路自适应）
#   C 规划超时  ：运行时把 plan_timeout_s 设为 0.001 s → 期望受控失败且码为 4(TIMEOUT) 或 2
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/fault-smoke-$TS.log"
SIM_LOG="$EVID/fault-sim-$TS.log"
MOVEIT_LOG="$EVID/fault-moveit-$TS.log"
SERVER_LOG="$EVID/fault-server-$TS.log"

SPAWN_X="${SPAWN_X:-4.8}"
SPAWN_Y="${SPAWN_Y:--0.58}"
SPAWN_YAW="${SPAWN_YAW:--1.5708}"

# 传输层：这里**刻意不导出** FASTRTPS_DEFAULT_PROFILES_FILE / ROS_LOCALHOST_ONLY。
# 实测相关性很清楚：本脚本（导出它们）会间歇性出现"夹爪命令下发后两指零行程"，
# 而 M6 抓取验收脚本（不导出）从未出现 —— 位置命令话题没有锁存，UDP-only/本地发现
# 会把下发那一次的消息弄丢。导航验收不需要夹爪，导出它们无妨；**凡涉及夹爪命令的路径
# 都不要开这两项**。真正解决 WSL 服务响应丢失的是前面的进程清理 + /dev/shm 清理。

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
probe_ready() {
  timeout 30 python3 "$WS/tools/layer_check.py" 6 2>/dev/null | grep -q "OK   $1"
}

# ---------------------------------------------------------------- 故障注入手段
SET_POSE_SERVICE=""
detect_set_pose_service() {
  SET_POSE_SERVICE=$(ign service -l 2>/dev/null | grep -m1 'set_pose' | tr -d '\r')
}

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

cleanup_stack() {
  say "--- 关闭 ---"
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
  sleep 2
  REMAIN=$(pgrep -fc 'ign gazebo' 2>/dev/null)
  REMAIN=${REMAIN:-0}
  say "残留 ign gazebo 进程数: $REMAIN"
}

say "=== M7 故障注入验收（抓空 / 箱体偏移 / 超时）==="
say "时间: $(date -Is)  出生位姿 ($SPAWN_X, $SPAWN_Y)"

# ---------------------------------------------------------------- 干净起步
pkill -f 'nav2.launch.py' 2>/dev/null
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f 'ign gazebo' 2>/dev/null
pkill -f move_group 2>/dev/null
pkill -f grasp_action_server 2>/dev/null
pkill -f object_perception 2>/dev/null
pkill -f parameter_bridge 2>/dev/null
pkill -f robot_state_publisher 2>/dev/null
pkill -f base_driver 2>/dev/null
sleep 6
if ! pgrep -f 'ros2|move_group|ign gazebo' >/dev/null 2>&1; then
  STALE=$(ls /dev/shm/fastrtps_* 2>/dev/null | wc -l)
  rm -f /dev/shm/fastrtps_* 2>/dev/null
  ros2 daemon stop >/dev/null 2>&1
  say "清理 FastRTPS 残留共享内存段: ${STALE} 个，并重启 ros2 daemon"
fi

# ---------------------------------------------------------------- 起栈
setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_perception:=true use_sim_time:=true gazebo_headless:=true \
  spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
  > "$SIM_LOG" 2>&1 &
SIM_PID=$!
say "1) 仿真 + 感知已启动（pid=$SIM_PID）"
DET_READY=0
for _ in $(seq 1 25); do
  if probe_ready /perception/detections; then DET_READY=1; break; fi
done
say "   检测就绪=$DET_READY"

setsid ros2 launch warehouse_manipulation moveit.launch.py use_sim_time:=true \
  > "$MOVEIT_LOG" 2>&1 &
MOVEIT_PID=$!
MOVEIT_READY=0
for _ in $(seq 1 30); do
  sleep 2
  if timeout 8 ros2 service list 2>/dev/null | grep -q '^/compute_ik$'; then
    MOVEIT_READY=1
    break
  fi
done
say "2) move_group 就绪=$MOVEIT_READY"

setsid ros2 launch warehouse_manipulation grasp.launch.py use_sim_time:=true \
  > "$SERVER_LOG" 2>&1 &
SERVER_PID=$!
sleep 8
say "3) 抓取动作服务器已启动（pid=$SERVER_PID）"
check "抓取动作服务器在线" bash -c "timeout 10 ros2 action list 2>/dev/null | grep -q '^/grasp_box\$'"

detect_set_pose_service
if [ -n "$SET_POSE_SERVICE" ]; then
  say "故障注入通道: $SET_POSE_SERVICE"
else
  say "FAIL  找不到 set_pose 服务，无法注入故障（本脚本的核心手段）"
  FAIL=$((FAIL + 1))
fi

# ---------------------------------------------------------------- 场景 A：抓空
say ""
say "=== 场景 A：抓空（捕获位姿后把箱子挪到 4.8/-1.55）==="
if [ -n "$SET_POSE_SERVICE" ]; then
  ( sleep 3; move_tote 4.8 -1.55 ) &
  if timeout 300 python3 "$WS/tools/fault_probe.py" 3 180 7 2>&1 | tee -a "$LOG"; then
    say "PASS  场景 A：空中无物时按 GRIP_SLIP(3) 受控失败"
  else
    say "FAIL  场景 A：未按预期的抓空行为失败"
    FAIL=$((FAIL + 1))
  fi
else
  say "SKIP  场景 A（无注入通道）"
fi

# ---------------------------------------------------------------- 场景 B：箱体偏移
say ""
say "=== 场景 B：箱体偏移（箱子侧移 0.05 m，感知应跟随真实位置并改变接近方向）==="
# 为什么用**侧向**偏移而不是前后：机械臂的抬起动作只在特定站距区间内可行（实测 0.47 m 可行，
# 把箱子挪近到 0.41 m 后抬起规划必失败 —— 那是工作空间限制，不是容错缺陷）。
# 侧移保持站距不变，却真正检验两件事：感知输出跟随实物位置、接近方向随目标方位改变。
if [ -n "$SET_POSE_SERVICE" ]; then
  move_tote 4.85 -1.15
  sleep 8
  # 判定用 controlled：PDF §8 要的是"按预期恢复**或安全失败**并给出 error_code"。
  # 目标侧移后，感知会给出新位姿（这一条已被位姿打印证实），但机械臂的**抬起动作只在
  # 较窄的站距/方位区间内可行**（实测：站距 0.47 m 可行；挪近到 0.41 m 或侧移 0.05 m 后
  # 抬起规划可能失败）。此时正确行为就是"安全失败 + 给出 error_code"，而不是硬撑成功。
  if timeout 300 python3 "$WS/tools/fault_probe.py" controlled 200 2>&1 | tee -a "$LOG"; then
    say "PASS  场景 B：目标偏移后按感知新位姿受控处理（恢复或安全失败）"
  else
    say "FAIL  场景 B：目标偏移后未受控处理"
    FAIL=$((FAIL + 1))
  fi
  move_tote 4.8 -1.15      # 复位，便于重复运行
  sleep 4
else
  say "SKIP  场景 B（无注入通道）"
fi

# ---------------------------------------------------------------- 场景 C：规划超时
say ""
say "=== 场景 C：规划超时（运行时把 plan_timeout_s 设为 0.001 s）==="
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

# ---------------------------------------------------------------- 受控性收尾
say ""
say "=== 受控性检查 ==="
check "全部故障注入后服务端仍在运行（未崩溃）" bash -c \
  "timeout 10 ros2 node list 2>/dev/null | grep -q grasp_action_server"
check "动作服务器仍可接受新目标" bash -c \
  "timeout 10 ros2 action list 2>/dev/null | grep -q '^/grasp_box\$'"

cleanup_stack

say ""
say "=== 结论 ==="
if [ "$DET_READY" -eq 1 ] && [ "$MOVEIT_READY" -eq 1 ] && [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   （三个故障场景均为受控失败/自恢复）"
else
  say "结果: FAIL   (检测=$DET_READY move_group=$MOVEIT_READY 失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$DET_READY" -eq 1 ] && [ "$MOVEIT_READY" -eq 1 ] && [ "$FAIL" -eq 0 ] && exit 0 || exit 1
