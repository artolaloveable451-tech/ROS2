#!/usr/bin/env bash
# warehouse_robot 运行期连通性验收（在 WSL 内执行）
#
# 为什么需要它：colcon build/test 全绿只证明"编译与静态检查通过"，
# 证明不了"launch 起来之后节点、话题、TF 真的连上了"。这里真的把 bringup 拉起来，
# 逐项探测，然后收尸离场。
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/smoke-$TS.log"
LAUNCH_LOG="$EVID/smoke-launch-$TS.log"
WAIT_SECONDS="${SMOKE_WAIT:-15}"

mkdir -p "$EVID"
cd "$WS" || exit 1

source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null

: > "$LOG"
say() { echo "$@" | tee -a "$LOG"; }

say "=== 运行期连通性验收 ==="
say "时间: $(date -Is)"

FAIL=0
check() {
  # check <描述> <命令...>
  local desc="$1"
  shift
  if "$@" >>"$LOG" 2>&1; then
    say "PASS  $desc"
  else
    say "FAIL  $desc"
    FAIL=$((FAIL + 1))
  fi
}

# TF 探测必须单独写：不能用 `timeout ... | grep`，
# 因为管道里 timeout 的退出码 124 会被 pipefail 放大成"检查失败"（假阴性）。
tf_present() {
  local parent="$1" child="$2" out
  out=$(timeout 10 ros2 run tf2_ros tf2_echo "$parent" "$child" 2>&1 || true)
  printf '%s' "$out" | grep -q 'Translation'
}

# ---- 启动 ----
setsid ros2 launch warehouse_bringup bringup.launch.py > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
say "已启动 bringup.launch.py (pid=$LAUNCH_PID)，最长等待 ${WAIT_SECONDS}s 就绪"

READY=0
for _ in $(seq 1 "$WAIT_SECONDS"); do
  sleep 1
  if ros2 node list 2>/dev/null | grep -q robot_state_publisher; then
    READY=1
    break
  fi
done
say "READY=$READY"
if [ "$READY" -ne 1 ]; then
  say "--- launch 输出（最后 30 行）---"
  tail -n 30 "$LAUNCH_LOG" | tee -a "$LOG"
fi

# ---- 逐项探测 ----
say "--- 节点清单 ---"
ros2 node list 2>&1 | tee -a "$LOG"

say "--- 话题清单 ---"
ros2 topic list 2>&1 | tee -a "$LOG"

check "节点 /robot_state_publisher 在线" \
  bash -c "ros2 node list | grep -q '^/robot_state_publisher$'"

check "话题 /robot_description 存在" \
  bash -c "ros2 topic list | grep -q '^/robot_description$'"

check "话题 /tf_static 存在" \
  bash -c "ros2 topic list | grep -q '^/tf_static$'"

check "/robot_description 有真实内容（xacro 已展开）" \
  bash -c "ros2 param get /robot_state_publisher robot_description | grep -qi warehouse_robot"

check "TF: base_link -> camera_link 可解析" tf_present base_link camera_link
check "TF: base_link -> imu_link 可解析" tf_present base_link imu_link
check "TF: base_link -> arm_base_link 可解析" tf_present base_link arm_base_link

check "launch 日志无 Traceback / [ERROR]" \
  bash -c "! grep -qiE 'traceback|\[ERROR\]' '$LAUNCH_LOG'"

# ---- 收尸 ----
say "--- 关闭 launch ---"
kill -INT -"$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null
sleep 3
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f 'robot_state_publisher' 2>/dev/null
sleep 1
REMAIN=$(pgrep -fc 'robot_state_publisher' 2>/dev/null)
REMAIN=${REMAIN:-0}
say "残留 robot_state_publisher 进程数: $REMAIN"
if [ "$REMAIN" -ne 0 ]; then
  FAIL=$((FAIL + 1))
  say "FAIL  仍有残留进程未被清理"
fi

say ""
say "=== 结论 ==="
if [ "$READY" -eq 1 ] && [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   (失败项=$FAIL)"
  say "证据文件: $LOG"
  exit 0
else
  say "结果: FAIL   (READY=$READY 失败项=$FAIL)"
  say "launch 输出: $LAUNCH_LOG"
  say "证据文件: $LOG"
  exit 1
fi
