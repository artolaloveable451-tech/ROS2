#!/usr/bin/env bash
# M8 验收（带卡死监视）：跑 tools/wsl_task_smoke.sh 的同时，用 tools/stall_monitor.py
# 每秒记录 /cmd_vel、/odom、/amcl_pose、四轮轮速，以及局部代价地图在机器人
# 0.6 m 半径内的致命/内切栅格数。
#
# 为什么不把监视逻辑塞进 wsl_task_smoke.sh：本轮是**单变量隔离实验**（只把局部
# 代价地图 voxel 层的 obstacle_min_range 抬到 0.55），验收脚本本身必须保持不动，
# 否则"改了哪一处、结果该归因给谁"就说不清了。
#
# 为什么所有输出都重定向到 /tmp 文件：后台 job 的 stdout 在本机会丢（已实测到
# 一次空结果），落盘之后不管 job 通道如何都能读回来。
set +u   # ROS 的 setup.bash 会引用未定义变量

WS="${WS:-$HOME/ros2_ws}"
MON_LOG="${MON_LOG:-/tmp/m8_stall_monitor.log}"
SMOKE_OUT="${SMOKE_OUT:-/tmp/m8_smoke_run.txt}"
WRAP_LOG="${WRAP_LOG:-/tmp/m8_wrapper.log}"

exec > "$WRAP_LOG" 2>&1

source /opt/ros/humble/setup.bash
cd "$WS" || exit 2
# 监视器必须和验收脚本共用同一个 DDS 环境，否则订阅不到任何话题
if [ -f "$WS/install/setup.bash" ]; then source "$WS/install/setup.bash"; fi

echo "=== 监视器启动 $(date +%H:%M:%S) ==="
python3 tools/stall_monitor.py > "$MON_LOG" 2>&1 &
MON_PID=$!
# 抓取几何探针：把"手臂实际到没到位"与"感知给的箱子点"一起落盘，
# 抓取失败时用来分摊底盘/手臂/感知三者的误差。
python3 tools/grasp_pose_probe.py > "${PROBE_LOG:-/tmp/m8_grasp_probe.log}" 2>&1 &
PROBE_PID=$!
sleep 2
if kill -0 "$MON_PID" 2>/dev/null; then
  echo "stall_monitor pid=$MON_PID 存活"
else
  echo "警告：stall_monitor 启动即退出，内容如下"
  tail -20 "$MON_LOG"
fi

echo "=== 验收开始 $(date +%H:%M:%S) ==="
bash tools/wsl_task_smoke.sh > "$SMOKE_OUT" 2>&1
RC=$?
echo "=== 验收结束 $(date +%H:%M:%S) SMOKE_RC=$RC ==="

kill "$MON_PID" 2>/dev/null
wait "$MON_PID" 2>/dev/null
kill "$PROBE_PID" 2>/dev/null
wait "$PROBE_PID" 2>/dev/null

echo "--- 验收脚本尾部 ---"
tail -45 "$SMOKE_OUT"
echo "--- 监视器日志行数 ---"
wc -l < "$MON_LOG"
echo "--- 抓取探针尾部 ---"
tail -12 "${PROBE_LOG:-/tmp/m8_grasp_probe.log}"
exit $RC
