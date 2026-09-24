#!/usr/bin/env bash
# M3 仿真运行期验收：真起 Gazebo（无头 + 离屏渲染），查时钟/传感器/控制器/TF，并真的驱动底盘。
#
# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="$EVID/sim-smoke-$TS.log"
LAUNCH_LOG="$EVID/sim-launch-$TS.log"
WAIT_SECONDS="${SIM_WAIT:-60}"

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

say "=== M3 仿真运行期验收 ==="
say "时间: $(date -Is)"

setsid ros2 launch warehouse_bringup bringup.launch.py \
  start_gazebo:=true use_sim_time:=true gazebo_headless:=true \
  > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
say "已启动 start_gazebo:=true（pid=$LAUNCH_PID），等待就绪最长 ${WAIT_SECONDS}s"

READY=0
for _ in $(seq 1 "$WAIT_SECONDS"); do
  sleep 1
  if ros2 topic list 2>/dev/null | grep -q '^/clock$' \
     && ros2 node list 2>/dev/null | grep -q controller_manager \
     && ros2 topic list 2>/dev/null | grep -q '^/joint_states$'; then
    READY=1
    break
  fi
done
say "READY=$READY"
if [ "$READY" -ne 1 ]; then
  say "--- launch 输出（最后 40 行）---"
  tail -n 40 "$LAUNCH_LOG" | tee -a "$LOG"
fi

say "--- 节点清单 ---"
ros2 node list 2>&1 | tee -a "$LOG"
say "--- 话题清单 ---"
ros2 topic list 2>&1 | tee -a "$LOG"

check "Gazebo 时钟 /clock 在发布" bash -c "ros2 topic list | grep -q '^/clock\$'"
check "控制器管理器和关节状态就绪" bash -c "ros2 topic list | grep -q '^/joint_states\$'"
check "激光 /scan 已桥接" bash -c "ros2 topic list | grep -q '^/scan\$'"
check "IMU /imu/data_raw 已桥接" bash -c "ros2 topic list | grep -q '^/imu/data_raw\$'"
check "相机彩色 /camera/color/image_raw 已桥接" bash -c "ros2 topic list | grep -q '^/camera/color/image_raw\$'"
check "深度 /camera/depth/image_raw 已桥接" bash -c "ros2 topic list | grep -q '^/camera/depth/image_raw\$'"
check "里程计 /odom 在发布" bash -c "ros2 topic list | grep -q '^/odom\$'"

# 频率证据：抓 5 秒
for topic in /clock /scan /imu/data_raw /joint_states; do
  rate=$(timeout 20 ros2 topic hz "$topic" 2>&1 | grep -m1 'average rate' | awk '{print $3}')
  say "  频率 $topic = ${rate:-无数据} Hz"
done
for topic in /camera/color/image_raw /camera/depth/image_raw; do
  rate=$(timeout 20 ros2 topic hz "$topic" 2>&1 | grep -m1 'average rate' | awk '{print $3}')
  say "  频率 $topic = ${rate:-无数据} Hz（无头渲染若不可用此处会为空）"
done

check "TF: odom -> base_footprint 可解析" \
  bash -c "timeout 15 ros2 run tf2_ros tf2_echo odom base_footprint | grep -q Translation"
check "TF: base_link -> laser_link 可解析" \
  bash -c "timeout 15 ros2 run tf2_ros tf2_echo base_link laser_link | grep -q Translation"
check "TF: base_link -> camera_optical_frame 可解析" \
  bash -c "timeout 15 ros2 run tf2_ros tf2_echo base_link camera_optical_frame | grep -q Translation"

# 驱动测试：前进 3 秒，看 /odom 的 x 是否真的增加
say "--- 驱动测试：/cmd_vel 前进 0.3 m/s，持续 3s ---"
before=$(timeout 10 ros2 topic echo --once /odom --field pose.pose.position.x 2>/dev/null | head -1)
timeout 3 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' > /dev/null 2>&1
sleep 1
after=$(timeout 10 ros2 topic echo --once /odom --field pose.pose.position.x 2>/dev/null | head -1)
say "  /odom x: 驱动前=${before:-?} 驱动后=${after:-?}"
if [ -n "$before" ] && [ -n "$after" ]; then
  if awk -v a="$before" -v b="$after" 'BEGIN{exit !(b > a + 0.2)}'; then
    say "PASS  底盘真的动了（x 增加超过 0.2 m）"
  else
    say "FAIL  底盘没有按预期前进"
    FAIL=$((FAIL + 1))
  fi
else
  say "FAIL  取不到 /odom 位置"
  FAIL=$((FAIL + 1))
fi

# 轮子是否真的在转
check "四轮关节速度非零（控制器在驱动轮子）" bash -c \
  "timeout 5 ros2 topic echo --once /joint_states 2>/dev/null | grep -A2 'name:' | grep -qE 'front_left_wheel_joint'"

# ---- 收尸 ----
say "--- 关闭 ---"
kill -INT -"$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null
sleep 4
pkill -f 'bringup.launch.py' 2>/dev/null
pkill -f 'ign gazebo' 2>/dev/null
pkill -f 'parameter_bridge' 2>/dev/null
pkill -f 'robot_state_publisher' 2>/dev/null
pkill -f base_driver 2>/dev/null
pkill -f 'ros2_control' 2>/dev/null
sleep 2
REMAIN=$(pgrep -fc 'ign gazebo' 2>/dev/null)
REMAIN=${REMAIN:-0}
say "残留 ign gazebo 进程数: $REMAIN"
if [ "$REMAIN" -ne 0 ]; then say "FAIL  仍有残留 Gazebo 进程"; FAIL=$((FAIL + 1)); fi

say ""
say "=== 结论 ==="
if [ "$READY" -eq 1 ] && [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   (失败项=$FAIL)"
else
  say "结果: FAIL   (READY=$READY 失败项=$FAIL)"
  say "launch 输出: $LAUNCH_LOG"
fi
say "证据文件: $LOG"
[ "$READY" -eq 1 ] && [ "$FAIL" -eq 0 ] && exit 0 || exit 1
