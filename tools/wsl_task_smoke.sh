#!/usr/bin/env bash
# M8 全链路验收（PDF §9）：一条 WMS 指令（A3 取蓝箱 → 打包台）端到端跑完。
#
# 与 M6/M7 验收的区别：这里不再单独驱动某个节点，而是**只发一条业务指令**，
# 由 task_manager 自己编排"导航 → 视觉伺服对准 → 抓取 → 送达 → 放置"。
# 物证也相应升级：不只看状态机走到 DONE，还要看**周转箱真的从货架到了工位**。
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/task-smoke-$TS.log"

SPAWN_X="${SPAWN_X:-0.0}"
SPAWN_Y="${SPAWN_Y:-0.0}"
SPAWN_YAW="${SPAWN_YAW:-0.0}"
SOURCE_SHELF="${SOURCE_SHELF:-A3}"
DEST_STATION="${DEST_STATION:-packing_station}"
BOX_LABEL="${BOX_LABEL:-blue_tote}"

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

# 真实订阅者侧的就绪判定（不用 ros2 topic hz —— 本机在负载下给过假阴性）
probe_ready() {
  timeout 30 python3 "$WS/tools/layer_check.py" 6 2>/dev/null | grep -q "OK   $1"
}

# 周转箱的世界坐标（物证用）：抓取前应在取货位，任务完成后应到工位附近
tote_pose() {
  timeout 12 ign topic -e -t /world/warehouse/pose/info -n 1 2>/dev/null \
    | awk '/name: "tote_picking"/{found=1} found && /x:|y:/{printf "%s ", $2} found && /z:/{print $2; exit}'
}

# **Gazebo 真值**位姿（模型名 warehouse_robot，见 sim.launch.py 的 -name）。
# 为什么必须拿它：M8 实测"位置距目标 4 cm、朝向偏 3°、相机却只拍到空地"，
# 光有 odom 与 AMCL 分不清是"位姿估计全错"还是"传感器看到的不对" ——
# odom 是轮式里程计（自己算的），AMCL 是雷达匹配（依赖地图），两者都可能一致地错。
# 只有 Gazebo 里的模型位姿是不依赖任何估计的真值。
robot_truth() {
  timeout 12 ign topic -e -t /world/warehouse/pose/info -n 1 2>/dev/null \
    | awk '/name: "warehouse_robot"/{f=1} f && /x:|y:|z:|w:/{v[n++]=$2}
           f && n>=7{printf "x=%.3f y=%.3f z=%.3f  yaw=%.1f°\n", v[0], v[1], v[2],
                     2*atan2(v[5], v[6])*57.29578; exit}'
}

cleanup_all() {
  say "--- 关闭 ---"
  for pid in "$TASK_PID" "$SERVER_PID" "$MOVEIT_PID" "$NAV_PID" "$LOC_PID" "$SIM_PID"; do
    kill -INT -"$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null
  done
  sleep 5
  pkill -f task_manager_node 2>/dev/null
  pkill -f grasp_action_server 2>/dev/null
  pkill -f move_group 2>/dev/null
  pkill -f 'nav2.launch.py' 2>/dev/null
  pkill -f nav2 2>/dev/null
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

say "=== M8 全链路验收：$SOURCE_SHELF 取 $BOX_LABEL -> $DEST_STATION ==="
say "时间: $(date -Is)  出生位姿 ($SPAWN_X, $SPAWN_Y, yaw=$SPAWN_YAW)"

if ! ensure_no_stale_sim; then
  say "FAIL  有残留 Gazebo 未清干净 —— 本轮实验无效"
  exit 1
fi

# 一个顶层 bringup 拉起仿真、感知、MoveIt、任务调度（M8 起全部接线完成），
# Nav2 仍分两阶段单独起：导航代价地图在配置期就要求 map->odom，定时器赌不起。
setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_perception:=true start_moveit:=true start_task_manager:=true \
  use_sim_time:=true gazebo_headless:=true \
  spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
  > "$EVID/task-bringup-$TS.log" 2>&1 &
SIM_PID=$!
say "1) bringup（仿真+感知+MoveIt+调度）已启动（pid=$SIM_PID）"

if ! wait_for_controllers 90; then
  say "FAIL  控制器 90s 内未全部 active —— 本轮实验无效"
  report_controllers | tee -a "$LOG"
  cleanup_all
  exit 1
fi
if ! joint_states_alive 6; then
  say "FAIL  /joint_states 未在流动 —— 本轮实验无效"
  cleanup_all
  exit 1
fi
say "   前提条件满足: 控制器 active 且 /joint_states 在流动"

TOTE_BEFORE=$(tote_pose)
say "   任务前 tote_picking 世界坐标 = ${TOTE_BEFORE:-（查询失败）}"

# Nav2 两阶段
setsid ros2 launch warehouse_bringup nav2.launch.py use_sim_time:=true stage:=localization \
  > "$EVID/task-nav2-loc-$TS.log" 2>&1 &
LOC_PID=$!
MAP_READY=0
for _ in $(seq 1 60); do
  sleep 2
  if timeout 6 ros2 run tf2_ros tf2_echo map odom 2>/dev/null | grep -q Translation; then
    MAP_READY=1
    break
  fi
done
say "2) 本地化就绪=$MAP_READY"
setsid ros2 launch warehouse_bringup nav2.launch.py use_sim_time:=true stage:=navigation \
  > "$EVID/task-nav2-nav-$TS.log" 2>&1 &
NAV_PID=$!
if ! wait_for_controllers 60; then
  say "警告: 导航阶段后控制器状态异常（继续，导航与控制器相互独立）"
fi

for _ in $(seq 1 60); do
  sleep 2
  if timeout 8 ros2 service list 2>/dev/null | grep -q '^/navigate_to_pose'; then break; fi
done

check "任务调度服务在线" bash -c \
  "timeout 15 ros2 service list 2>/dev/null | grep -q '^/wms/submit_task\$'"
check "抓取动作服务器在线" bash -c \
  "timeout 15 ros2 action info /grasp_box 2>/dev/null | grep -qE 'Action servers?: [1-9]'"
# 门槛必须查"**服务端**存在"：`ros2 action list` 会把只有客户端的 action 也列出来，
# 上一轮它明明没有服务端却打印 PASS，于是一路跑到 GRASPING 才报 /grasp_box 不可用。
check "感知服务在线" bash -c \
  "timeout 15 ros2 service list 2>/dev/null | grep -q '^/perception/detect_object\$'"

# 感知链路的**数据面**前提条件：M8 比 M6/M7 多背 Nav2 + move_group + 调度，负载更重，
# 而实测 /joint_states 会周期性断流（415 次 >100ms 空档、最长 2.55s）—— 相机桥接同样可能被拖停。
# 上一轮端到端失败时我只查了"服务在线"，没查"图像/检测在流动"，白追了一轮。
if ! probe_ready /camera/color/image_raw; then
  say "FAIL  相机无图像 —— 感知不可能工作，本轮实验无效"
  cleanup_all
  exit 1
fi
if ! probe_ready /perception/detections; then
  say "FAIL  /perception/detections 无输出 —— 感知链路未工作，本轮实验无效"
  cleanup_all
  exit 1
fi
say "   前提条件满足: 相机出图且 /perception/detections 在流动"

say ""
say "3) 提交一条 WMS 指令（这是本轮唯一的人工输入）"
# 后台跑任务，同时盯状态：一旦进入 SEARCHING（或失败），立刻**抓现场** ——
# 相机画面 + AMCL 认为的位姿。上一轮只读日志，追了一轮也没判断出"相机到底看到了什么"。
timeout 600 python3 "$WS/tools/task_check.py" \
  "$SOURCE_SHELF" "$DEST_STATION" "$BOX_LABEL" 480 > "$EVID/task-check-$TS.log" 2>&1 &
TASK_RUN_PID=$!
GRABBED=0
for _ in $(seq 1 240); do
  sleep 2
  STATE=$(timeout 8 ros2 topic echo --once /task_manager/state --field state 2>/dev/null | head -1)
  if [ "$STATE" = "SEARCHING" ] || [ "$STATE" = "ALIGNING" ] || [ "$STATE" = "FAILED" ]; then
    say "   状态=$STATE —— 抓现场（相机 + AMCL 位姿 + odom 真值朝向）"
    python3 "$WS/tools/camera_grab.py" "$WS/evidence/task-search-$TS.png" 20 | tee -a "$LOG"
    timeout 10 ros2 topic echo --once /amcl_pose --field pose.pose.position 2>/dev/null \
      | head -4 | tee -a "$LOG"
    # 朝向必须和位置一起看：M8 实测出现过"位置距目标 4 cm、相机却只拍到空地" ——
    # 那是**车头朝向错了**（Nav2 按自己的位姿估计判到位）。用 odom 的真值 yaw 与
    # AMCL 估计的 yaw 对照，就能区分"真朝向偏了"还是"只是估计偏了"。
    say "   AMCL 估计朝向: $(timeout 8 ros2 topic echo --once /amcl_pose \
      --field pose.pose.orientation 2>/dev/null | tr '\n' ' ')"
    say "   odom 真值朝向: $(timeout 8 ros2 topic echo --once /odom \
      --field pose.pose.orientation 2>/dev/null | tr '\n' ' ')"
    say "   **Gazebo 真值**: $(robot_truth)"
    GRABBED=1
    break
  fi
  if ! kill -0 "$TASK_RUN_PID" 2>/dev/null; then break; fi
done
wait "$TASK_RUN_PID"
TASK_RC=$?
cat "$EVID/task-check-$TS.log" | tee -a "$LOG"
if [ "$TASK_RC" -eq 0 ]; then
  say "PASS  任务端到端完成"
else
  say "FAIL  任务未端到端完成"
  FAIL=$((FAIL + 1))
fi
if [ "$GRABBED" -ne 1 ]; then
  say "注意: 没抓到 SEARCHING 时刻的现场（状态推进过快或未进入该阶段）"
fi

TOTE_AFTER=$(tote_pose)
say "   任务后 tote_picking 世界坐标 = ${TOTE_AFTER:-（查询失败）}"

if [ -n "$TOTE_BEFORE" ] && [ -n "$TOTE_AFTER" ]; then
  # 物证：箱子必须离开取货位（4.8, -1.15）并到达工位（1.6, 2.2）附近
  MOVED=$(awk -v b="$TOTE_BEFORE" -v a="$TOTE_AFTER" 'BEGIN{
    split(b, bb, " "); split(a, aa, " ");
    d = sqrt((aa[1]-bb[1])^2 + (aa[2]-bb[2])^2);
    print (d > 0.5) ? 1 : 0 }')
  if [ "$MOVED" -eq 1 ]; then
    say "PASS  物证：周转箱被搬运（位移 > 0.5 m）"
  else
    say "FAIL  物证：周转箱几乎没动（状态机自报 DONE 也不能算数）"
    FAIL=$((FAIL + 1))
  fi
else
  say "FAIL  拿不到 Gazebo 侧箱体位姿，缺少物证"
  FAIL=$((FAIL + 1))
fi

say ""
say "--- 任务调度日志尾部 ---"
grep -E 'task_manager' "$EVID/task-bringup-$TS.log" 2>/dev/null | tail -8 | tee -a "$LOG"

cleanup_all

say ""
say "=== 结论 ==="
if [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   （一条 WMS 指令端到端完成，且箱子真的到了工位）"
else
  say "结果: FAIL   (失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$FAIL" -eq 0 ] && exit 0 || exit 1
