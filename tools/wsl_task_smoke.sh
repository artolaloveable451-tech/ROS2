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

# 演示开关（默认值 = 验收原行为，一字不变）：
#   GAZEBO_HEADLESS=false  用 WSLg 把 Gazebo 窗口投到 Windows 桌面（tools/wsl_gui_demo.sh 用）
#   DEMO_KEEP_ALIVE=1      结论跑完后**不关栈**，人能继续看着窗口（配 tools/wsl_stop_sim.sh 收尾）
# 演示为什么不另写一份脚本：必须和验收共用同一条代码路径，否则"演示正常、验收失败"
# 这类漂移没法归因 —— 这里只翻开关，流程本身不动。
GAZEBO_HEADLESS="${GAZEBO_HEADLESS:-true}"
DEMO_KEEP_ALIVE="${DEMO_KEEP_ALIVE:-0}"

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

# 周转箱的真值位姿 + "站没站直"：输出的第 4 个数是箱子自身 z 轴在世界 z 上的投影
# （1 - 2(qx²+qy²)）。1.0 = 完全立正，0 = 躺倒，-1 = 底朝天。只看 xyz 无法区分
# "箱子端正放在台面上"和"箱子侧翻躺在地上" —— M8 实测前者被人当成后者放过去了。
tote_truth() {
  timeout 12 ign topic -e -t /world/warehouse/pose/info -n 1 2>/dev/null \
    | awk '/name: "tote_picking"/{f=1} f && /x:|y:|z:|w:/{v[n++]=$2}
           f && n>=7{printf "%.3f %.3f %.3f %.3f\n", v[0], v[1], v[2],
                     1 - 2*(v[3]*v[3] + v[4]*v[4]); exit}'
}

# 机器人的世界坐标（用于对照 AMCL 估计，判断"持箱行驶有没有把定位带偏"）
robot_xy() {
  timeout 12 ign topic -e -t /world/warehouse/pose/info -n 1 2>/dev/null \
    | awk '/name: "warehouse_robot"/{f=1} f && /x:|y:/{v[n++]=$2}
           f && n>=2{printf "%.3f %.3f\n", v[0], v[1]; exit}'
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

# ros2 daemon 既会给假失败、也会自己坏掉：坏掉时所有 `ros2 topic echo` 立刻抛
# `xmlrpc.client.Fault: <class 'RuntimeError'>: !rclpy.ok()` 而**不是**返回数据 ——
# 2026-10-07 的复验就吃了这个亏：CLI 一路报错，"本地化就绪"白等 8 分钟，
# 现象还被误读成"脚本卡死"。验收里多处要读话题，起栈前先把 daemon 重启干净。
ros2 daemon stop >/dev/null 2>&1
sleep 1
ros2 daemon start >/dev/null 2>&1
sleep 2
say "   已重启 ros2 daemon（CLI 读话题前提）"

# 一个顶层 bringup 拉起仿真、感知、MoveIt、任务调度（M8 起全部接线完成），
# Nav2 仍分两阶段单独起：导航代价地图在配置期就要求 map->odom，定时器赌不起。
setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_perception:=true start_moveit:=true start_task_manager:=true \
  use_sim_time:=true gazebo_headless:=$GAZEBO_HEADLESS \
  spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
  > "$EVID/task-bringup-$TS.log" 2>&1 &
SIM_PID=$!
say "1) bringup（仿真+感知+MoveIt+调度）已启动（pid=$SIM_PID）"

# 控制器门读这份日志：spawner 的 "Configured and activated" 是硬事实，比 ros2 CLI 可靠
# （本机 daemon 坏掉时 CLI 会假失败，2026-10-07 那次还卡死十几分钟，整轮验收作废）。
export CONTROLLER_LOG="$EVID/task-bringup-$TS.log"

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
start_localization() {
  setsid ros2 launch warehouse_bringup nav2.launch.py use_sim_time:=true stage:=localization \
    > "$EVID/task-nav2-loc-$TS.log" 2>&1 &
  LOC_PID=$!
}
# 本地化必须真的 active 才谈得上导航。20261017-215640 那轮 AMCL 只打印到 "Creating"、
# lifecycle_manager 卡在 bringup，旧实现把这条检查当"信息性"（40 s 后照旧往下走），
# 于是把环境问题记成了任务失败：任务 0.2 s 就吃了一个"取货点导航失败"。
# 判据只用 /amcl 的生命周期状态：本地化日志里 "Managed nodes are active" 与它同时出现，
# 而 map->odom 变换要等 AMCL 激活后才有，用 tf2_echo 判会在激活前白等（实测每轮 6 s 超时，
# 201412 那轮"就绪=0"就是这么来的）。
# 30 次 x 2 s 不成，就整段重启一次本地化；两次都不行判"本轮实验无效"。
map_ready() {
  ros2 lifecycle get /amcl 2>/dev/null | grep -q active
}
LOC_PID=
MAP_READY=0
for LOC_TRY in 1 2; do
  start_localization
  for _ in $(seq 1 30); do
    sleep 2
    if map_ready; then MAP_READY=1; break; fi
  done
  if [ "$MAP_READY" -eq 1 ]; then break; fi
  say "   本地化第 $LOC_TRY 次未 active，重启 nav2 本地化段"
  kill -INT "$LOC_PID" 2>/dev/null
  sleep 3
  kill -9 "$LOC_PID" 2>/dev/null
  sleep 2
done
say "2) 本地化就绪=$MAP_READY"
if [ "$MAP_READY" -ne 1 ]; then
  say "FAIL 本地化未 active —— 本轮实验无效"
  cleanup_all
  exit 1
fi
setsid ros2 launch warehouse_bringup nav2.launch.py use_sim_time:=true stage:=navigation \
  > "$EVID/task-nav2-nav-$TS.log" 2>&1 &
NAV_PID=$!
if ! wait_for_controllers 60; then
  say "警告: 导航阶段后控制器状态异常（继续，导航与控制器相互独立）"
fi

for _ in $(seq 1 60); do
  sleep 2
  if timeout 30 python3 "$WS/tools/endpoint_check.py" action /navigate_to_pose 5 \
      >/dev/null 2>&1; then break; fi
done

# 端点存在 ≠ 生命周期已 active：bt_navigator 节点已经在图里、但 controller_server 还在
# configuring 时，NavigateToPose 会被**立刻拒绝**（20261017-185921 演示轮就是这么失败的：
# 任务提交后 0.2 s 就报"取货点导航失败"，而 nav2 日志显示生命周期当时还没走完）。
NAV_ACTIVE=0
for _ in $(seq 1 60); do
  CONTROLLER_STATE=$(timeout 10 ros2 lifecycle get /controller_server 2>/dev/null)
  NAVIGATOR_STATE=$(timeout 10 ros2 lifecycle get /bt_navigator 2>/dev/null)
  case "$CONTROLLER_STATE" in
    *active*) case "$NAVIGATOR_STATE" in *active*) NAV_ACTIVE=1 ;; esac ;;
  esac
  if [ "$NAV_ACTIVE" -eq 1 ]; then break; fi
  sleep 2
done
say "3) 导航生命周期 active=$NAV_ACTIVE（controller_server / bt_navigator）"
if [ "$NAV_ACTIVE" -ne 1 ]; then
  say "FAIL  导航生命周期未 active —— 本轮实验无效"
  cleanup_all
  exit 1
fi

# 三个前提都改用 tools/endpoint_check.py（DDS 图 + ActionClient），不走 ros2 daemon：
# 本机 daemon 会坏，`ros2 service list` / `ros2 action info` 会给假阴性 —— M8 复验时
# 抓取动作服务器明明在线却被判 FAIL。另外，门槛必须查"**服务端**存在"：
# `ros2 action list` 会把只有客户端的 action 也列出来，于是上一轮一路跑到 GRASPING
# 才报 /grasp_box 不可用。
check "任务调度服务在线" bash -c \
  "timeout 30 python3 \"$WS/tools/endpoint_check.py\" service /wms/submit_task 20 | grep -q '^OK'"
check "抓取动作服务器在线" bash -c \
  "timeout 45 python3 \"$WS/tools/endpoint_check.py\" action /grasp_box 25 | grep -q '^OK'"
check "感知服务在线" bash -c \
  "timeout 30 python3 \"$WS/tools/endpoint_check.py\" service /perception/detect_object 20 \
   | grep -q '^OK'"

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
say "4) 提交一条 WMS 指令（这是本轮唯一的人工输入）"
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
TOTE_TRUTH=$(tote_truth)
say "   任务后 tote_picking 世界坐标 = ${TOTE_AFTER:-（查询失败）}"
say "   任务后 tote_picking 真值 x y z 立正度 = ${TOTE_TRUTH:-（查询失败）}"

# 物证二的**前置检查**：箱子到没到台面，还得看它有没有真的脱手。
# 为什么必须加这一条：20261017-190332 实跑里机器人把箱子搬到台子旁边、还夹在夹爪里
# 悬在台面上方 4 cm（Gazebo 真值 z=0.466、立正度 0.921），旧判据只看箱子位姿，
# 物证二照样 PASS —— "箱子悬在台面上方"和"箱子放在台面上"在位姿上几乎一模一样，
# 只有夹爪开口能把这二者分开。读数来自 tools/gripper_state.py（被动只读，不改状态）。
# 开口分界 0.30 的来历（都是实测）：两指被箱壁顶住时开口 0.3040~0.3057（README 记过
# 接触确认 0.3008、放置抓取 0.3049）；箱子脱手后指爪收到底或合到空夹位，开口
# 0.2280~0.2840；两指全开时 0.3400。0.30 卡在 0.2840 与 0.3040 之间：空夹一侧留了
# 0.0160 余量，而分界偏紧的方向是安全的那一侧 —— 读数偏低只会把"还夹着"判得更肯定，
# 不会把已经放下的箱子判成还夹着。
# 这段必须排在 kill 仿真**之前**：它读的是活的 /joint_states，栈一关就再也取不到了。
GRIPPER_CARRYING=0
GRIPPER_LINE=$(timeout 20 python3 "$WS/tools/gripper_state.py" 2>/dev/null | tail -1)
GRIPPER_OPENING=$(printf '%s\n' "$GRIPPER_LINE" | awk '{
  for (i = 1; i <= NF; i++) {
    if ($i ~ /^开口=[0-9]+\.[0-9]+$/) { sub(/^开口=/, "", $i); print $i; exit }
  } }')
if [ -z "$GRIPPER_OPENING" ]; then
  # 读数缺失只警告：这是"没测到"，不是"测到没放下"。拿没测到的东西给任务定罪，
  # 会把"话题断流"误报成"任务失败"—— 而任务本身的判定已经由物证一/三各管一段。
  say "WARN  夹爪开口读数缺失（最后一行：${GRIPPER_LINE:-（无输出）}）"
else
  HOLDING=$(awk -v g="$GRIPPER_OPENING" 'BEGIN{ print (g < 0.30) ? 1 : 0 }')
  if [ "$HOLDING" -eq 1 ]; then
    say "FAIL  物证二：任务结束时夹爪仍夹着箱子（开口=${GRIPPER_OPENING}，箱子没有被放下）"
    FAIL=$((FAIL + 1))
    GRIPPER_CARRYING=1
  else
    say "   夹爪已松开：开口=${GRIPPER_OPENING} ≥ 0.30"
  fi
fi

if [ -n "$TOTE_BEFORE" ] && [ -n "$TOTE_AFTER" ]; then
  # 物证一：箱子必须离开取货位（4.8, -1.15）
  MOVED=$(awk -v b="$TOTE_BEFORE" -v a="$TOTE_AFTER" 'BEGIN{
    split(b, bb, " "); split(a, aa, " ");
    d = sqrt((aa[1]-bb[1])^2 + (aa[2]-bb[2])^2);
    print (d > 0.5) ? 1 : 0 }')
  if [ "$MOVED" -eq 1 ]; then
    say "PASS  物证一：周转箱被搬运（位移 > 0.5 m）"
  else
    say "FAIL  物证一：周转箱几乎没动（状态机自报 DONE 也不能算数）"
    FAIL=$((FAIL + 1))
  fi

  # 物证二：箱子必须**放在台面上**，而不是被丢在台前的地上。
  # 为什么必须加这一条：原判据只有"位移 > 0.5 m"，而 M8 实测箱子从 0.45 m 掉到
  # (3.278, 2.196, 0.100) 并侧翻（roll=1.5708）—— 位移 1.8 m，判据照样 PASS。
  # 台面顶 0.35 m、箱高 0.15 m -> 端正放好的箱心 z = 0.425；地面上的箱心 z ≈ 0.075。
  # 立正度 = 箱子自身 z 轴在世界 z 上的投影，> 0.7 才算没翻（侧翻 = 0，底朝天 = -1）。
  ON_TABLE=$(awk -v t="$TOTE_TRUTH" 'BEGIN{
    if (t == "") { print 0; exit }
    split(t, v, " ");
    x = v[1]; y = v[2]; z = v[3]; up = v[4];
    ok_pos = (x >= 1.0 && x <= 2.2 && y >= 1.8 && y <= 2.6 && z >= 0.33 && z <= 0.55);
    ok_up  = (up > 0.7);
    print (ok_pos && ok_up) ? 1 : 0 }')
  if [ "$GRIPPER_CARRYING" -eq 1 ]; then
    # 夹爪还夹着箱子时，位姿**恰好落在**台面框里也不能算"放下"（20261017-190332 就是
    # 悬在台面上方 4 cm 被判 PASS）。这一笔 FAIL 已由上面的开口检查记过，这里只把物证二
    # 的结论也标成 FAIL，不再重复 +1 —— 同一次失败记两笔会让"失败项"计数虚高。
    say "FAIL  物证二：夹爪未松开，箱子没有被放到台面上（真值：${TOTE_TRUTH:-查询失败}）"
  elif [ "$ON_TABLE" -eq 1 ]; then
    say "PASS  物证二：周转箱端正放在打包台面上（x 1.0~2.2, y 1.8~2.6, z≈0.425, 未侧翻）"
  else
    say "FAIL  物证二：周转箱不在台面上或已侧翻（真值：${TOTE_TRUTH:-查询失败}）"
    FAIL=$((FAIL + 1))
  fi
else
  say "FAIL  拿不到 Gazebo 侧箱体位姿，缺少物证"
  FAIL=$((FAIL + 1))
fi

# 物证三：定位保真。M8 实测送达段 AMCL 与真值差了约 2.5 m 却仍"到位"——
# 没有这一条，机器人可以对着一个完全错误的位姿宣布成功（真值一查就露）。
AMCL_XY=$(timeout 10 ros2 topic echo --once /amcl_pose --field pose.pose.position 2>/dev/null \
  | awk '/x:/{x=$2} /y:/{y=$2} END{ if (x != "" && y != "") printf "%.3f %.3f\n", x, y }')
TRUTH_XY=$(robot_xy)
if [ -n "$AMCL_XY" ] && [ -n "$TRUTH_XY" ]; then
  LOC=$(awk -v a="$AMCL_XY" -v t="$TRUTH_XY" 'BEGIN{
    split(a, aa, " "); split(t, tt, " ");
    d = sqrt((aa[1]-tt[1])^2 + (aa[2]-tt[2])^2);
    printf "%.3f %d\n", d, (d < 0.5) ? 1 : 0 }')
  LOC_D=${LOC%% *}
  LOC_OK=${LOC##* }
  say "   定位保真：AMCL=($AMCL_XY)  Gazebo 真值=($TRUTH_XY)  误差=${LOC_D} m"
  if [ "$LOC_OK" -eq 1 ]; then
    say "PASS  物证三：AMCL 与真值一致（误差 < 0.5 m）"
  else
    say "FAIL  物证三：定位漂移过大（误差 ${LOC_D} m ≥ 0.5 m，DONE 不可信）"
    FAIL=$((FAIL + 1))
  fi
else
  say "FAIL  物证三：拿不到 AMCL 位姿或机器人真值（AMCL='${AMCL_XY}' 真值='${TRUTH_XY}'）"
  FAIL=$((FAIL + 1))
fi

say ""
say "--- 任务调度日志尾部 ---"
grep -E 'task_manager' "$EVID/task-bringup-$TS.log" 2>/dev/null | tail -8 | tee -a "$LOG"

case "$DEMO_KEEP_ALIVE" in
  1|true|yes)
    say "演示模式：整套栈保持运行（Gazebo 窗口留着）。关闭请执行: bash tools/wsl_stop_sim.sh"
    ;;
  *)
    cleanup_all
    ;;
esac

say ""
say "=== 结论 ==="
if [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   （一条 WMS 指令端到端完成，且箱子真的到了工位）"
else
  say "结果: FAIL   (失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$FAIL" -eq 0 ] && exit 0 || exit 1
