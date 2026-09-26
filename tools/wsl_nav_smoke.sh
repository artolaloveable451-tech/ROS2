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

# 只用 UDPv4、禁用 FastRTPS 的共享内存传输。
# WSL 下反复起停后 /dev/shm 会积累 fastrtps_* 残留段，导致"节点起得来但**服务响应丢失**"：
# 实测 map_server 在 activate 阶段建好 bond 后，change_state 的响应永远回不来，生命周期
# 管理器随即放弃整支 -> map 帧不存在 -> Nav2 只起一半却仍对导航目标回 SUCCEEDED。
# 详见 tools/fastrtps_udp_only.xml。必须在任何节点启动之前导出。
export FASTRTPS_DEFAULT_PROFILES_FILE="$WS/tools/fastrtps_udp_only.xml"
export ROS_LOCALHOST_ONLY=1

# 两阶段启动 + 六个节点逐个探测，每轮探测本身要花时间，所以给足预算（可用 NAV_WAIT 覆盖）
WAIT_SECONDS="${NAV_WAIT:-120}"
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

# 六个生命周期节点必须**全部** active，缺一不可。
# 踩过的坑（全量回归第 1 次）：旧门只查 controller_server/amcl/bt_navigator 三个，
# 而 controller_server 是"激活后又死掉"的（紧随一次完整仿真之后，内存压力下被系统回收）。
# 门放行 → map_server 仍 unconfigured、planner_server/controller_server 已不在，
# 但 bt_navigator 在缺规划器与控制器的情况下回了 **SUCCEEDED**，机器人一步没动
# （采样 80 条、峰值 0.000 m/s、终点≈起点）。只看动作状态会被彻底骗过。
NAV2_NODES="map_server amcl planner_server controller_server bt_navigator behavior_server"

nav2_all_active() {
  for node in $NAV2_NODES; do
    timeout 8 ros2 lifecycle get "/$node" 2>/dev/null \
      | grep -qE '^[[:space:]]*active' || return 1
  done
  return 0
}

nav2_report_states() {
  for node in $NAV2_NODES; do
    state=$(timeout 8 ros2 lifecycle get "/$node" 2>/dev/null | head -1)
    say "  $node: ${state:-未知}"
  done
}

cleanup_nav() {
  say "--- 关闭 ---"
  kill -INT -"$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null
  kill -INT -"$LOCALIZATION_PID" 2>/dev/null || kill -INT "$LOCALIZATION_PID" 2>/dev/null
  kill -INT -"$NAV2_PID" 2>/dev/null || kill -INT "$NAV2_PID" 2>/dev/null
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
}

say "=== M4 导航运行期验收 ==="
say "时间: $(date -Is)  目标: ($GOAL_X, $GOAL_Y)"

# 起之前先清掉**上一轮的残留**。跨轮残留的 Nav2 实例会与新实例抢同名节点/服务，
# 实测症状有两个，都很隐蔽：
#   controller_server 直接崩：Node '/local_costmap/local_costmap' has already been added to an executor
#   map_server 拿到**未重写**的参数文件：parameter 'yaml_filename' is not initialized
#     （RewrittenYaml 的产物被另一个实例的原始 params 覆盖/抢占）
# 结论：验收脚本必须自己保证"从干净状态起步"，不能假设上一轮收拾干净了。
pkill -f 'nav2.launch.py' 2>/dev/null
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f 'ign gazebo' 2>/dev/null
pkill -f map_server 2>/dev/null
pkill -f amcl 2>/dev/null
pkill -f planner_server 2>/dev/null
pkill -f controller_server 2>/dev/null
pkill -f bt_navigator 2>/dev/null
pkill -f behavior_server 2>/dev/null
pkill -f lifecycle_manager 2>/dev/null
pkill -f move_group 2>/dev/null
pkill -f parameter_bridge 2>/dev/null
pkill -f robot_state_publisher 2>/dev/null
pkill -f base_driver 2>/dev/null
sleep 6

# 清掉 FastRTPS 的**残留共享内存段**再启动。
# 为什么必须做：进程被强杀后 /dev/shm 里的 fastrtps_* 段不会回收（实测堆到 54 个、跨 2 小时），
# 新节点可能挂到死段上，症状是**节点起得来但服务完全不响应** —— map_server 的 get_state
# 要 79 s 才超时，而同一轮 controller_server 却正常 active。后果是 map_server configure 失败，
# map 帧不存在，整套 Nav2 只起一半，却仍能对导航目标回 SUCCEEDED（假通过）。
# 只在确认没有 ROS 进程时清理，避免打断正在运行的节点。
if ! pgrep -f 'ros2|move_group|ign gazebo' >/dev/null 2>&1; then
  STALE=$(ls /dev/shm/fastrtps_* 2>/dev/null | wc -l)
  rm -f /dev/shm/fastrtps_* 2>/dev/null
  ros2 daemon stop >/dev/null 2>&1
  say "清理 FastRTPS 残留共享内存段: ${STALE} 个，并重启 ros2 daemon"
else
  say "警告: 仍有 ROS 进程在跑，跳过共享内存清理（结果可能不可信）"
fi

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true use_sim_time:=true gazebo_headless:=true \
  > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
# 这里**故意不传 start_nav2**：bringup.launch.py 的 start_nav2 是真接线的，会拉起一整套
# Nav2；而本脚本下面还要按阶段起 Nav2。两者同时存在 = **两套 Nav2**（两个 map_server、
# 两个 amcl、两个生命周期管理器），服务响应会被另一个实例吃掉，症状是
#   "Failed to change state for node: map_server"、`ros2 lifecycle get` 时好时坏、
#   Nav2 只起一半却仍对导航目标回 SUCCEEDED。规则：**Nav2 全流程只允许一个实例**。
# （原注释写"start_nav2 未接线"是过期的，照它写就踩了这个坑。）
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

# Nav2 **按条件分两阶段**启动，不用固定延时：
#   阶段一：只起本地化（map_server + amcl）
#   阶段二：等 map->odom **真的可解析**之后再起导航（planner/controller/bt…）
# 为什么不能一把起完或只加延时：导航代价地图在**配置期**就要求 map->odom，早一步起
# 就 configure 失败，而生命周期管理器**不会重试**、直接放弃整支 —— 实测 AMCL 未发出
# map->odom 时 planner_server 永远停在 unconfigured，整套 Nav2 只剩一半却仍回 SUCCEEDED。
setsid ros2 launch warehouse_bringup nav2.launch.py use_sim_time:=true stage:=localization \
  > "$EVID/nav2-localization-$TS.log" 2>&1 &
LOCALIZATION_PID=$!
say "Nav2 阶段一（本地化）已启动（pid=$LOCALIZATION_PID），等待 map -> odom"

MAP_TF_READY=0
for _ in $(seq 1 60); do
  sleep 2
  if timeout 6 ros2 run tf2_ros tf2_echo map odom 2>/dev/null | grep -q Translation; then
    MAP_TF_READY=1
    break
  fi
done
say "map -> odom 就绪=$MAP_TF_READY"
if [ "$MAP_TF_READY" -ne 1 ]; then
  say "--- 本地化阶段日志尾部（AMCL 常见原因：拿不到初始位姿/扫描）---"
  tail -n 20 "$EVID/nav2-localization-$TS.log" | tee -a "$LOG"
fi

setsid ros2 launch warehouse_bringup nav2.launch.py use_sim_time:=true stage:=navigation \
  > "$EVID/nav2-navigation-$TS.log" 2>&1 &
NAV2_PID=$!
say "Nav2 阶段二（导航）已启动（pid=$NAV2_PID），等待六个生命周期节点就绪，最长 ${WAIT_SECONDS}s"

READY=0
for _ in $(seq 1 "$WAIT_SECONDS"); do
  sleep 2
  if nav2_all_active; then
    READY=1
    break
  fi
done
say "READY=$READY（判据：六个生命周期节点全部 active）"
if [ "$READY" -ne 1 ]; then
  say "--- launch 输出（最后 30 行）---"
  tail -n 30 "$LAUNCH_LOG" | tee -a "$LOG"
fi

say "--- Nav2 生命周期状态 ---"
nav2_report_states

check "地图话题 /map 存在" bash -c "ros2 topic list | grep -q '^/map\$'"
check "代价地图 /local_costmap/costmap 存在" bash -c "ros2 topic list | grep -q 'local_costmap/costmap\$'"
check "TF: map -> odom 可解析（AMCL 在工作）" \
  bash -c "timeout 15 ros2 run tf2_ros tf2_echo map odom | grep -q Translation"

# 发目标前**复核一次**：就绪门通过之后节点仍可能被系统回收（内存压力），
# 而"半套 Nav2"照样能对目标回 SUCCEEDED —— 那是最危险的假通过。
if ! nav2_all_active; then
  say "FAIL  发目标前复核失败：Nav2 生命周期节点不齐，本轮结果无意义，直接判失败"
  nav2_report_states
  cleanup_nav
  say "证据文件: $LOG"
  exit 1
fi
say "PASS  发目标前复核：六个生命周期节点仍全部 active"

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
SAMPLES=$(grep -c . "$EVID/nav-cmdvel-$TS.log" 2>/dev/null)
# 不能写 `|| echo 0`：grep -c 对空文件会**自己打印 0 并返回 1**，追加后得到 "0\n0"
# 这种多行值，下面的 [ -lt ] 直接报 integer expression expected（实测踩过两次）。
SAMPLES=${SAMPLES:-0}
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

cleanup_nav

say ""
say "=== 结论 ==="
if [ "$READY" -eq 1 ] && [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   (失败项=$FAIL)"
else
  say "结果: FAIL   (READY=$READY 失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$READY" -eq 1 ] && [ "$FAIL" -eq 0 ] && exit 0 || exit 1
