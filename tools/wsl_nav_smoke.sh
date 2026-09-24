#!/usr/bin/env bash
# M4 导航运行期验收：仿真 + Nav2，发一个 NavigateToPose 目标到 A3 货架前，测定点精度与限速。
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/nav-smoke-$TS.log"
LAUNCH_LOG="$EVID/nav-launch-$TS.log"
WAIT_SECONDS="${NAV_WAIT:-90}"
GOAL_X="${GOAL_X:-3.9}"
GOAL_Y="${GOAL_Y:-0.0}"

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

say "=== M4 导航运行期验收 ==="
say "时间: $(date -Is)  目标: ($GOAL_X, $GOAL_Y)"

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_nav2:=true use_sim_time:=true gazebo_headless:=true \
  > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
# Nav2 必须在机器人的 odom TF 就绪之后再起：costmap 激活时若拿不到 TF，
# 生命周期管理器会停在 inactive，之后 NavigateToPose 一律被拒（本轮实测踩过）。
echo "等待机器人 odom TF 就绪..."
for _ in $(seq 1 40); do
  sleep 2
  if timeout 6 ros2 run tf2_ros tf2_echo odom base_footprint 2>/dev/null | grep -q Translation; then
    echo "odom TF 已就绪"
    break
  fi
done
# 顶层 start_nav2 目前已声明但未接线（见 bringup.launch.py 注释），这里显式单独起 Nav2，
# 避免"以为接线了其实没接"的假象
setsid ros2 launch warehouse_bringup nav2.launch.py use_sim_time:=true \
  > "$EVID/nav2-launch-$TS.log" 2>&1 &
NAV2_PID=$!
say "已启动（pid=$LAUNCH_PID），等待 Nav2 生命周期节点就绪，最长 ${WAIT_SECONDS}s"

READY=0
for _ in $(seq 1 "$WAIT_SECONDS"); do
  sleep 2
  if timeout 8 ros2 lifecycle get /controller_server 2>/dev/null | grep -qE '^[[:space:]]*active' \
     && timeout 8 ros2 lifecycle get /amcl 2>/dev/null | grep -qE '^[[:space:]]*active' \
     && timeout 8 ros2 lifecycle get /bt_navigator 2>/dev/null | grep -qE '^[[:space:]]*active'; then
    READY=1
    break
  fi
done
say "READY=$READY"
if [ "$READY" -ne 1 ]; then
  say "--- launch 输出（最后 30 行）---"
  tail -n 30 "$LAUNCH_LOG" | tee -a "$LOG"
fi

say "--- Nav2 生命周期状态 ---"
for node in map_server amcl planner_server controller_server bt_navigator behavior_server; do
  state=$(timeout 8 timeout 8 ros2 lifecycle get "/$node" 2>/dev/null | head -1)
  say "  $node: ${state:-未知}"
done

check "地图话题 /map 存在" bash -c "ros2 topic list | grep -q '^/map\$'"
check "代价地图 /local_costmap/costmap 存在" bash -c "ros2 topic list | grep -q 'local_costmap/costmap\$'"
check "TF: map -> odom 可解析（AMCL 在工作）" \
  bash -c "timeout 15 ros2 run tf2_ros tf2_echo map odom | grep -q Translation"

# 记录起点
start_x=$(timeout 10 ros2 topic echo --once /odom --field pose.pose.position.x 2>/dev/null | head -1)
say "起点 x=${start_x:-?}"

# 限速必须在**导航过程中**采样：上一版是目标完成之后才采样，读到 0，等于没测
timeout 400 ros2 topic echo /cmd_vel --field linear.x > "$EVID/nav-cmdvel-$TS.log" 2>&1 &
VEL_PID=$!
say "--- 发送 NavigateToPose 目标 ($GOAL_X, $GOAL_Y) ---"
timeout 180 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: $GOAL_X, y: $GOAL_Y, z: 0.0}, \
   orientation: {w: 1.0}}}}" > "$EVID/nav-goal-$TS.log" 2>&1
GOAL_RC=$?
say "send_goal 退出码=$GOAL_RC"
tail -n 6 "$EVID/nav-goal-$TS.log" | tee -a "$LOG"

check "NavigateToPose 返回成功" bash -c "grep -q 'status: 4\|SUCCEEDED\|Goal finished with status: SUCCEEDED' '$EVID/nav-goal-$TS.log'"

end_x=$(timeout 10 ros2 topic echo --once /odom --field pose.pose.position.x 2>/dev/null | head -1)
end_y=$(timeout 10 ros2 topic echo --once /odom --field pose.pose.position.y 2>/dev/null | head -1)
say "终点 (x, y) = (${end_x:-?}, ${end_y:-?})，目标 ($GOAL_X, $GOAL_Y)"

if [ -n "$end_x" ] && [ -n "$end_y" ]; then
  if awk -v ex="$end_x" -v ey="$end_y" -v gx="$GOAL_X" -v gy="$GOAL_Y" \
     'BEGIN{dx=ex-gx; dy=ey-gy; exit !(sqrt(dx*dx+dy*dy) < 0.35)}'; then
    say "PASS  定点精度优于 0.35 m（Nav2 默认 xy_goal_tolerance）"
  else
    say "FAIL  定点精度不达标"
    FAIL=$((FAIL + 1))
  fi
fi

# 限速检查：全程采样 /cmd_vel，任何时刻线速度都不得超过 0.5 m/s（含 10% 容差）
say "--- 限速统计（导航全程后台采样）---"
kill "$VEL_PID" 2>/dev/null
SAMPLES=$(grep -c . "$EVID/nav-cmdvel-$TS.log" 2>/dev/null || echo 0)
max_v=$(awk 'BEGIN{m=0} {v=$1+0; if (v<0) v=-v; if (v>m) m=v} END{printf "%.3f", m}' "$EVID/nav-cmdvel-$TS.log" 2>/dev/null)
say "  导航期间采样 $SAMPLES 条，最大 |linear.x| = ${max_v:-0}"
if [ "${SAMPLES:-0}" -lt 20 ]; then
  say "FAIL  采样量不足(${SAMPLES:-0} 条)，限速验收无效（不算通过）"
  FAIL=$((FAIL + 1))
fi
if [ -n "$max_v" ]; then
  if awk -v m="$max_v" 'BEGIN{exit !(m <= 0.55)}'; then
    say "PASS  线速度未超过 0.5 m/s（10% 容差）"
    # 只有"没超限"是不够的：PDF §4 要求以 0.5 m/s 行驶，跑不到同样算不达标
    if awk -v m="$max_v" 'BEGIN{exit !(m >= 0.35)}'; then
      say "PASS  巡航速度达到要求区间（峰值 ${max_v} m/s，目标 0.5）"
    else
      say "FAIL  巡航速度偏低（峰值 ${max_v} < 0.35），未满足 0.5 m/s 行驶要求"
      FAIL=$((FAIL + 1))
    fi
  else
    say "FAIL  线速度超过限制: $max_v"
    FAIL=$((FAIL + 1))
  fi
fi

say "--- 关闭 ---"
kill -INT -"$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null
sleep 4
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f 'nav2.launch.py' 2>/dev/null
pkill -f 'ign gazebo' 2>/dev/null
pkill -f nav2 2>/dev/null
pkill -f 'parameter_bridge' 2>/dev/null
pkill -f robot_state_publisher 2>/dev/null
pkill -f base_driver 2>/dev/null
sleep 2
REMAIN=$(pgrep -fc 'ign gazebo' 2>/dev/null)
REMAIN=${REMAIN:-0}
say "残留 ign gazebo 进程数: $REMAIN"

say ""
say "=== 结论 ==="
if [ "$READY" -eq 1 ] && [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   (失败项=$FAIL)"
else
  say "结果: FAIL   (READY=$READY 失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$READY" -eq 1 ] && [ "$FAIL" -eq 0 ] && exit 0 || exit 1
