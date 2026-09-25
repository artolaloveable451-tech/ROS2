#!/usr/bin/env bash
# warehouse_robot 构建 + 测试 + 证据采集（在 WSL 内执行）
#
# 设计要点（三条都是踩过坑之后写下的）：
#   1) 每次构建前清掉 build/install/log 做全量重建 —— 增量构建的"绿"可能来自上次残留，
#      不足以作为验收证据；
#   2) 结尾必须显式 exit 非零：否则最后一条命令（tee）的退出码会让上层把 FAIL 当成功；
#   3) 不能用 set -u：ROS 的 setup.bash 会引用未定义变量而直接报错。
set -o pipefail

WS="${WS:-$HOME/ros2_ws}"
EVID="$WS/evidence"
TS="$(date +%Y%m%d-%H%M%S)"
SUMMARY="$EVID/evidence-$TS.txt"
PKGS="warehouse_msgs warehouse_description warehouse_gazebo warehouse_bringup warehouse_imu warehouse_perception warehouse_manipulation warehouse_task_manager"

mkdir -p "$EVID"
cd "$WS" || exit 1

source /opt/ros/humble/setup.bash

{
  echo "=== warehouse_robot 构建证据 ==="
  echo "时间        : $(date -Is)"
  echo "工作区      : $WS"
  echo "ROS_DISTRO  : ${ROS_DISTRO:-<未 source>}"
  echo "colcon      : $(command -v colcon || echo 缺失)"
  echo
} | tee "$SUMMARY"

echo "--- 全量重建：清理 build/ install/ log/ ---" | tee -a "$SUMMARY"
rm -rf build install log

echo "--- colcon build --symlink-install ---" | tee -a "$SUMMARY"
colcon build --symlink-install 2>&1 | tee "$EVID/build-$TS.log"
BUILD_RC=${PIPESTATUS[0]}
echo "BUILD_RC=$BUILD_RC" | tee -a "$SUMMARY"

echo "--- colcon test ---" | tee -a "$SUMMARY"
colcon test 2>&1 | tee "$EVID/test-$TS.log"
TEST_RC=${PIPESTATUS[0]}
echo "TEST_RC=$TEST_RC" | tee -a "$SUMMARY"

echo "--- colcon test-result --verbose ---" | tee -a "$SUMMARY"
colcon test-result --verbose 2>&1 | tee "$EVID/test-result-$TS.txt" | tail -n 8
TESTRESULT_RC=${PIPESTATUS[0]}
echo "TESTRESULT_RC=$TESTRESULT_RC" | tee -a "$SUMMARY"

# 运行期核对：按精确包名逐个查，不用 grep '^warehouse_'（会误匹配系统自带的 warehouse_ros）
source install/setup.bash 2>/dev/null || true

echo "--- xacro 校验（colcon 不解析 URDF，损坏的 xacro 能一路绿到 launch 才炸）---" | tee -a "$SUMMARY"
XACRO_FAIL=0
for x in $(find src -name "*.xacro" | sort); do
  if xacro "$x" > /dev/null 2>/tmp/_xacro.err; then
    echo "  OK   $x" | tee -a "$SUMMARY"
  else
    echo "  FAIL $x" | tee -a "$SUMMARY"
    head -3 /tmp/_xacro.err | tee -a "$SUMMARY"
    XACRO_FAIL=$((XACRO_FAIL + 1))
  fi
done

echo "--- 8 个包在环境中是否可见 ---" | tee -a "$SUMMARY"
PKG_MISSING=0
for p in $PKGS; do
  if ros2 pkg prefix "$p" >/dev/null 2>&1; then
    echo "OK   $p" | tee -a "$SUMMARY"
  else
    echo "MISS $p" | tee -a "$SUMMARY"
    PKG_MISSING=$((PKG_MISSING + 1))
  fi
done
echo "PACKAGES_MISSING=$PKG_MISSING" | tee -a "$SUMMARY"

echo "--- 自定义接口（warehouse_msgs）---" | tee -a "$SUMMARY"
ros2 interface list 2>/dev/null | grep 'warehouse_msgs' | tee -a "$SUMMARY"
IFACE_RC=${PIPESTATUS[0]}
echo "IFACE_RC=$IFACE_RC" | tee -a "$SUMMARY"

echo "--- 已注册的可执行入口 ---" | tee -a "$SUMMARY"
for p in warehouse_imu warehouse_perception warehouse_task_manager warehouse_manipulation warehouse_bringup; do
  out=$(ros2 pkg executables "$p" 2>/dev/null)
  if [ -n "$out" ]; then
    echo "$out" | tee -a "$SUMMARY"
  else
    echo "$p: (本阶段暂无节点，按里程碑补齐)" | tee -a "$SUMMARY"
  fi
done

VERDICT=1
if [ "$BUILD_RC" -eq 0 ] && [ "$TEST_RC" -eq 0 ] && [ "$TESTRESULT_RC" -eq 0 ] && [ "$PKG_MISSING" -eq 0 ] && [ "$XACRO_FAIL" -eq 0 ]; then
  VERDICT=0
fi

{
  echo
  echo "=== 结论 ==="
  if [ "$VERDICT" -eq 0 ]; then
    echo "结果: PASS   (build=$BUILD_RC test=$TEST_RC test-result=$TESTRESULT_RC missing_pkgs=$PKG_MISSING)"
  else
    echo "结果: FAIL   (build=$BUILD_RC test=$TEST_RC test-result=$TESTRESULT_RC missing_pkgs=$PKG_MISSING)"
  fi
  echo "证据文件: $SUMMARY"
} | tee -a "$SUMMARY"

exit $VERDICT
