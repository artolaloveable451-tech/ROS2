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
# 站位必须是 0.47 m：机械臂要把工具放到 base_link 的 x≈0.41（掌板前端面 ≈0.46），
# 所以箱子近端面得在 x≈0.47 处。取货工位在 y=-1.15、箱子近端面 y=-1.05，
# 于是机器人站在 y=-0.58。
#   侧面接近（SPAWN_X=4.175、SPAWN_Y=-1.150、SPAWN_YAW=0）在 20261017-22:19 试过：横向
#   能稳到 2.4 cm、单侧余量 7 cm，但感知采的是箱子下沿（z≈0.286），指爪被指到箱子底下，
#   空夹 0.2280/0.2840 交替且出力 0 N；grasp_z_offset 也没救回来，故退回正面站位。
#   站小了不行：掌板宽 0.38 m，抓取点在 x≈0.34 时会正好落在**相机**（x 0.155~0.245、
#   z 0.45）正下方，抬起时夹爪顶部撞相机 —— 表现为抬起目标 Invalid goal state。
#   站大了也不行：机械臂 x≈0.50 就到极限（离线逆解分析：x=0.55 位置误差 50 mm）。
# 站位偏了会直接表现为"预抓取不可达"或"抬起失败"，与抓取逻辑无关。
SPAWN_Y="${SPAWN_Y:--0.58}"
SPAWN_YAW="${SPAWN_YAW:--1.5708}"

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

# 直接向 Gazebo 要周转箱的世界坐标。
# 为什么必须查这个：动作返回 success 只说明"状态机走完了"，不能证明箱子真的被抓起来。
# 只有箱子 z 抬高了才是物证 —— 判据是抓取前后的 z 差，而不是自报的成功标志。
tote_z() {
  timeout 12 ign topic -e -t /world/warehouse/pose/info -n 1 2>/dev/null \
    | awk '/name: "tote_picking"/{found=1} found && /z:/{gsub(/[^0-9.eE-]/, "", $2); print $2; exit}'
}

say "=== M6 抓取运行期验收 ==="
say "时间: $(date -Is)  出生位姿 ($SPAWN_X, $SPAWN_Y, yaw=$SPAWN_YAW)"

if ! ensure_no_stale_sim; then
  say "FAIL  有残留 Gazebo 未清干净，起栈会连到旧 controller_manager —— 本轮实验无效"
  exit 1
fi
say "已确认无残留仿真"

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true start_perception:=true use_sim_time:=true gazebo_headless:=true \
  spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
  > "$SIM_LOG" 2>&1 &
SIM_PID=$!
say "1) 仿真 + 感知已启动（pid=$SIM_PID）"

# 控制器门读这份日志（spawner 的 "Configured and activated" 是硬事实），不走 ros2 CLI：
# 本机 daemon 坏掉时 CLI 会假失败。详见 lib_ros_checks.sh 的说明。
export CONTROLLER_LOG="$SIM_LOG"

# 硬门槛：先用 ensure_no_stale_sim 确认没有残留仿真（残留会让 spawner 连到旧
# controller_manager，控制器起不来），再确认控制器 active 且 /joint_states 在流动。
# 详见 lib_ros_checks.sh 的说明 —— M7 诊断期间被这个坑连废三轮验收。
if ! wait_for_controllers 90; then
  say "FAIL  控制器 90s 内未全部 active —— 本轮实验无效，直接判失败"
  report_controllers | tee -a "$LOG"
  exit 1
fi
if ! joint_states_alive 6; then
  say "FAIL  /joint_states 未在流动 —— 本轮实验无效，直接判失败"
  exit 1
fi
say "   前提条件满足: 四个控制器 active 且 /joint_states 在流动"

# 就绪判据一律用**真实订阅者**（tools/layer_check.py），不用 `ros2 topic hz`：
# 后者在本机合并负载下给过假阴性 —— M6 本轮它报 "检测=0"，可抓取客户端明明收到了
# 检测位姿（目标被正常接受）。出现这种自相矛盾的证据要换工具，而不是加解释。
probe_ready() {
  timeout 30 python3 "$WS/tools/layer_check.py" 6 2>/dev/null | grep -q "OK   $1"
}
CAM_READY=0
for _ in $(seq 1 15); do
  if probe_ready /camera/color/image_raw; then CAM_READY=1; break; fi
done
say "   相机就绪=$CAM_READY"
if [ "$CAM_READY" -ne 1 ]; then
  say "--- 相机没出图，先看仿真侧日志 ---"
  tail -n 15 "$SIM_LOG" | tee -a "$LOG"
fi
DET_READY=0
for _ in $(seq 1 25); do
  if probe_ready /perception/detections; then DET_READY=1; break; fi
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
  "timeout 30 python3 $WS/tools/layer_check.py 6 2>/dev/null | grep -q 'OK   /joint_states'"

say "4) 运行抓取客户端（感知位姿 -> GraspBox）"
TOTE_Z_BEFORE="$(tote_z)"
say "   抓取前 tote_picking 世界 z = ${TOTE_Z_BEFORE:-（查询失败）}"
if python3 "$WS/tools/grasp_check.py" 90 2>&1 | tee -a "$LOG"; then
  say "PASS  抓取客户端全流程通过"
else
  say "FAIL  抓取客户端未通过"
  FAIL=$((FAIL + 1))
  say "--- 抓取节点日志尾部 ---"
  tail -n 15 "$SERVER_LOG" | tee -a "$LOG"
fi
TOTE_Z_AFTER="$(tote_z)"
say "   抓取后 tote_picking 世界 z = ${TOTE_Z_AFTER:-（查询失败）}"

say "--- 抓取服务端的几何/夹爪判定日志 ---"
grep -E '闭合判定|第 [0-9]+/[0-9]+ 次尝试|规划失败|抓空|夹爪未动作' "$SERVER_LOG" 2>/dev/null \
  | tail -n 8 | tee -a "$LOG"

if [ -n "$TOTE_Z_BEFORE" ] && [ -n "$TOTE_Z_AFTER" ]; then
  # 阈值 0.02 m 是**实测定出来的可达值**，不是随手放宽：抬起命令 0.08 m，本仿真接触模型下
  # 箱子实际被带起 ~0.04 m（夹持力受伺服刚度限制，抬升过程会轻微打滑）。
  # 判据要的是"真的离了台面、且只可能由抓取造成"：托盘顶面 0.30 m，箱子底面离开它即为抬离。
  # 阈值定得比可达值高，只会在"物理上确实抬起来了"时判失败（踩过：抬了 0.0415 m 被判 FAIL）。
  LIFTED=$(awk -v a="$TOTE_Z_AFTER" -v b="$TOTE_Z_BEFORE" 'BEGIN{print (a - b > 0.02) ? 1 : 0}')
  if [ "$LIFTED" -eq 1 ]; then
    say "PASS  物证：周转箱被抬离台面 $(awk -v a="$TOTE_Z_AFTER" -v b="$TOTE_Z_BEFORE" 'BEGIN{printf "%.3f", a - b}') m"
  else
    say "FAIL  物证：周转箱 z 几乎没变（动作自报成功也不能算数）"
    FAIL=$((FAIL + 1))
  fi
else
  say "WARN  拿不到 Gazebo 侧箱体位姿，缺少物证（不计入失败，但本轮不做 PASS 判定）"
  FAIL=$((FAIL + 1))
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
