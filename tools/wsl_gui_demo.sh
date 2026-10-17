#!/usr/bin/env bash
# M8 GUI 演示：让同一条验收流水线在**看得见的 Gazebo 窗口**里跑一遍，
# 用 WSLg 把窗口投到 Windows 桌面（DISPLAY=:0 / WAYLAND_DISPLAY=wayland-0）。
#
# 为什么不另写一份演示脚本：演示必须和验收共用同一条代码路径，否则"演示里好好的、
# 验收里失败"这种漂移没法归因。这里只翻 tools/wsl_task_smoke.sh 的两个开关：
#   GAZEBO_HEADLESS=false  开窗口
#   DEMO_KEEP_ALIVE=1      跑完不关栈，人能继续看（收尾用 tools/wsl_stop_sim.sh）
set +u   # ROS 的 setup.bash 会引用未定义变量

WS="${WS:-$HOME/ros2_ws}"
DEMO_LOG="${DEMO_LOG:-/tmp/gui_demo.log}"

exec > "$DEMO_LOG" 2>&1

echo "=== M8 GUI 演示 $(date +%H:%M:%S) ==="
echo "DISPLAY=${DISPLAY:-（未设置）}  WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-（未设置）}"
if [ ! -d /mnt/wslg ]; then
  echo "警告：没有 /mnt/wslg —— 本 WSL 未启用 WSLg，Gazebo 窗口不会出现在 Windows 桌面"
  echo "      （窗口会退化成无显示运行；这不是程序错误）"
fi
cd "$WS" || exit 2

GAZEBO_HEADLESS=false DEMO_KEEP_ALIVE=1 bash tools/wsl_task_smoke.sh
RC=$?
echo "=== 演示结束 $(date +%H:%M:%S) RC=$RC ==="
if [ "$RC" -eq 0 ]; then
  echo "结论：PASS —— 一条 WMS 指令端到端跑完，箱子真的到了打包台"
else
  echo "结论：FAIL —— 详见上面的结论段与 evidence/task-smoke-*.log"
fi
echo "整套栈仍在运行（Gazebo 窗口留着）。关闭: bash tools/wsl_stop_sim.sh"
exit $RC
