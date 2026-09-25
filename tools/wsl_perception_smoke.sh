#!/usr/bin/env bash
# M5 视觉感知运行期验收：仿真里让机器人面向 A3 货架，验证 RGB-D 检测输出 base_link 位姿。
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/perc-smoke-$TS.log"
LAUNCH_LOG="$EVID/perc-launch-$TS.log"
PERC_LOG="$EVID/perc-node-$TS.log"
WAIT_SIM="${PERC_SIM_WAIT:-60}"
WAIT_DET="${PERC_DET_WAIT:-60}"

# 面向 A3 货架出生：A3 在 (4.8, -1.6)，机器人放在 (4.8, 0.4) 朝 -y，箱子在正前方 2 m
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

say "=== M5 视觉感知运行期验收 ==="
say "时间: $(date -Is)  出生位姿: ($SPAWN_X, $SPAWN_Y, yaw=$SPAWN_YAW)"

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true use_sim_time:=true gazebo_headless:=true \
  spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW \
  > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
say "仿真已启动（pid=$LAUNCH_PID），等待相机出图"

CAMERA_READY=0
for _ in $(seq 1 "$WAIT_SIM"); do
  sleep 2
  rate=$(timeout 8 ros2 topic hz /camera/color/image_raw 2>/dev/null | grep -m1 'average rate' | awk '{print $3}')
  if [ -n "$rate" ]; then
    say "  相机出图 ${rate} Hz"
    CAMERA_READY=1
    break
  fi
done
say "CAMERA_READY=$CAMERA_READY"

setsid ros2 launch warehouse_perception perception.launch.py use_sim_time:=true \
  > "$PERC_LOG" 2>&1 &
PERC_PID=$!
say "感知节点已启动（pid=$PERC_PID）"

DET_READY=0
for _ in $(seq 1 "$WAIT_DET"); do
  sleep 2
  rate=$(timeout 8 ros2 topic hz /perception/detections 2>/dev/null | grep -m1 'average rate' | awk '{print $3}')
  if [ -n "$rate" ]; then
    say "  /perception/detections 出数 ${rate} Hz"
    DET_READY=1
    break
  fi
done
say "DET_READY=$DET_READY"
if [ "$DET_READY" -ne 1 ]; then
  say "--- 感知节点日志（最后 20 行）---"
  tail -n 20 "$PERC_LOG" | tee -a "$LOG"
fi

check "话题 /perception/detections 存在" bash -c "ros2 topic list | grep -q '^/perception/detections\$'"
check "话题 /perception/markers 存在" bash -c "ros2 topic list | grep -q '^/perception/markers\$'"
check "检测帧率不低于 2 Hz" bash -c \
  "r=\$(timeout 8 ros2 topic hz /perception/detections 2>/dev/null | grep -m1 'average rate' | awk '{print \$3}'); [ -n \"\$r\" ] && awk -v r=\"\$r\" 'BEGIN{exit !(r>=2)}'"

say "--- 抓一条检测结果 ---"
timeout 15 ros2 topic echo --once /perception/detections > "$EVID/perc-sample-$TS.log" 2>&1
grep -E 'label:|box_id:|confidence:|pose_valid:|distance_m:|frame_id:' "$EVID/perc-sample-$TS.log" | head -8 | tee -a "$LOG"

check "label 是 blue_tote" bash -c "grep -q 'label: blue_tote' '$EVID/perc-sample-$TS.log'"
check "位姿有效（pose_valid: true）" bash -c "grep -q 'pose_valid: true' '$EVID/perc-sample-$TS.log'"
check "frame_id 是 base_link" bash -c "grep -q 'frame_id: base_link' '$EVID/perc-sample-$TS.log'"

dist=$(grep -m1 'distance_m:' "$EVID/perc-sample-$TS.log" | awk '{print $2}')
say "  检测距离 = ${dist:-?} m"
if [ -n "$dist" ]; then
  if awk -v d="$dist" 'BEGIN{exit !(d > 1.0 && d < 3.5)}'; then
    say "PASS  距离落在合理区间（面向 A3 货架约 2 m）"
  else
    say "FAIL  距离不合理: $dist"
    FAIL=$((FAIL + 1))
  fi
fi

# base_link 下的 z：机器人 base_link 高 0.075 m，箱体中心 0.64/1.04 m -> 相对高 0.57/0.97 m
z=$(grep -A4 'position:' "$EVID/perc-sample-$TS.log" | grep -m1 'z:' | awk '{print $2}')
say "  base_link 下 z = ${z:-?} m"
if [ -n "$z" ]; then
  if awk -v z="$z" 'BEGIN{exit !(z > 0.2 && z < 1.3)}'; then
    say "PASS  z 与货架层高一致"
  else
    say "FAIL  z 不合理: $z"
    FAIL=$((FAIL + 1))
  fi
fi

say "--- 调用检测服务 ---"
timeout 25 ros2 service call /perception/detect_object warehouse_msgs/srv/DetectObject \
  "{target_class: 'blue_tote', return_all: false, min_confidence: 0.0}" \
  > "$EVID/perc-service-$TS.log" 2>&1
tail -n 5 "$EVID/perc-service-$TS.log" | tee -a "$LOG"
check "服务返回 found=True" bash -c "grep -q 'found=True' '$EVID/perc-service-$TS.log'"

say "--- 关闭 ---"
kill -INT -"$PERC_PID" 2>/dev/null || kill -INT "$PERC_PID" 2>/dev/null
kill -INT -"$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null
sleep 4
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f 'perception.launch.py' 2>/dev/null
pkill -f 'object_perception_node' 2>/dev/null
pkill -f 'ign gazebo' 2>/dev/null
pkill -f 'parameter_bridge' 2>/dev/null
pkill -f robot_state_publisher 2>/dev/null
pkill -f base_driver 2>/dev/null
sleep 2
REMAIN=$(pgrep -fc 'ign gazebo' 2>/dev/null)
REMAIN=${REMAIN:-0}
say "残留 ign gazebo 进程数: $REMAIN"

say ""
say "=== 结论 ==="
if [ "$CAMERA_READY" -eq 1 ] && [ "$DET_READY" -eq 1 ] && [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   (失败项=$FAIL)"
else
  say "结果: FAIL   (相机=$CAMERA_READY 检测=$DET_READY 失败项=$FAIL)"
fi
say "证据文件: $LOG"
[ "$CAMERA_READY" -eq 1 ] && [ "$DET_READY" -eq 1 ] && [ "$FAIL" -eq 0 ] && exit 0 || exit 1
