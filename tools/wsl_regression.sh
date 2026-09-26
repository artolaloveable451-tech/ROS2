#!/usr/bin/env bash
# 全量回归：把 M0-M6 的验收阶梯从底到顶跑一遍，每一级都是运行期连通性证据。
#
# 为什么需要这个脚本：
#   为打通 M6，动过 URDF（夹爪几何/指轴/摩擦）、SRDF（相邻关系）、world（取货工位）、
#   LiDAR 安装位、相机取样方式 —— 这些**跨里程碑**的改动可能悄悄破坏已经验收过的阶段。
#   单点重验（只跑抓取）证明不了"没坏别处"，所以需要一条从构建到抓取的完整阶梯，
#   每级独立判定并汇总，输出可直接作为验收证据。
#
# 用法：
#   bash tools/wsl_regression.sh              # 构建 + 仿真 + 抓取（约 10 分钟）
#   WITH_NAV=1 bash tools/wsl_regression.sh   # 额外包含 M4 导航（约 15 分钟）

# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
WITH_NAV="${WITH_NAV:-0}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
OUT="$EVID/regression-$TS.log"

mkdir -p "$EVID"
cd "$WS" || exit 1
: > "$OUT"
say() { echo "$@" | tee -a "$OUT"; }
FAIL=0

# 传输层设置必须在**任何节点启动之前**生效，并被子脚本继承：
# 只用 UDPv4、禁用 FastRTPS 共享内存传输（WSL 下 SHM 残留段会导致服务响应丢失，
# 详见 tools/fastrtps_udp_only.xml）。
export FASTRTPS_DEFAULT_PROFILES_FILE="$WS/tools/fastrtps_udp_only.xml"
export ROS_LOCALHOST_ONLY=1

settle() {
  # 级与级之间必须真正冷却。Gazebo + Nav2 连着跑会在内存压力下被系统回收部分节点 ——
  # 首轮回归就撞上：controller_server "激活后又死掉"，map_server 停在 unconfigured，
  # 只剩半套 Nav2，却对目标回了 SUCCEEDED（机器人一步没动）。
  say "--- 冷却与清理残留（15 s）---"
  pkill -f 'ign gazebo' 2>/dev/null
  pkill -f nav2 2>/dev/null
  pkill -f move_group 2>/dev/null
  pkill -f 'bringup.launch.py' 2>/dev/null
  pkill -f parameter_bridge 2>/dev/null
  pkill -f robot_state_publisher 2>/dev/null
  pkill -f base_driver 2>/dev/null
  pkill -f object_perception 2>/dev/null
  pkill -f grasp_action_server 2>/dev/null
  sleep 15
  # FastRTPS 的共享内存段在进程被强杀后会残留，累积后会让新节点"起得来但服务不响应"
  # （实测：map_server 的 get_state 79 s 才超时 → Nav2 只起一半 → 假 SUCCEEDED）。
  if ! pgrep -f 'ros2|move_group|ign gazebo' >/dev/null 2>&1; then
    rm -f /dev/shm/fastrtps_* 2>/dev/null
    ros2 daemon stop >/dev/null 2>&1
  fi
  say "内存: $(free -m | awk '/Mem:/{print $3"/"$2" MB used"}')"
}

step() {
  local name="$1"
  local script="$2"
  say ""
  say "########## $name ##########"
  settle
  if bash "$script" >>"$OUT" 2>&1; then
    say "PASS  $name"
  else
    say "FAIL  $name"
    FAIL=$((FAIL + 1))
    say "--- 该级输出尾部 ---"
    tail -n 20 "$OUT"
  fi
}

say "=== M0-M6 全量回归 ==="
say "时间: $(date -Is)"
say "范围: 构建与单元测试 / 仿真连通性 / 感知与抓取$([ "$WITH_NAV" = "1" ] && echo ' / 导航')"

step "M0-M1 构建 + 单元测试 + 接口与 xacro 校验" tools/wsl_build.sh
step "M3 仿真连通性（时钟/传感器/控制器/麦轮运动学）" tools/wsl_sim_smoke.sh
if [ "$WITH_NAV" = "1" ]; then
  step "M4 Nav2 定点导航" tools/wsl_nav_smoke.sh
fi
step "M5+M6 视觉感知与 C++ MoveIt2 抓取（含物证）" tools/wsl_grasp_smoke.sh

say ""
say "=== 全量回归结论 ==="
if [ "$FAIL" -eq 0 ]; then
  say "结果: PASS   (所有级别通过)"
else
  say "结果: FAIL   (失败级别数=$FAIL)"
fi
say "证据文件: $OUT"
[ "$FAIL" -eq 0 ] && exit 0 || exit 1
