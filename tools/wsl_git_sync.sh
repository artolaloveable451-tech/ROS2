#!/usr/bin/env bash
# warehouse_robot git 提交 + 状态快照（在 WSL 内执行）
# 用法: wsl_git_sync.sh "M0 基建: 8 包骨架与接口契约"
set -o pipefail  # 不能用 -u：ROS 的 setup.bash 会引用未定义变量

WS="${WS:-$HOME/ros2_ws}"
MSG="${1:-chore: sync}"

cd "$WS" || exit 1

if [ ! -d .git ]; then
  git init -q -b main
  # 仓库局部身份：不污染你全局的 git 配置
  git config user.name "warehouse-robot-dev"
  git config user.email "dev@example.com"
  echo "已初始化 git 仓库（分支 main，局部身份 warehouse-robot-dev <dev@example.com>）"
fi

git add -A
if git diff --cached --quiet; then
  echo "无改动可提交"
else
  git commit -q -m "$MSG"
  echo "已提交: $MSG"
fi

echo "--- git log (最近 10 条) ---"
git --no-pager log --oneline --decorate -n 10
echo "--- 工作区状态 ---"
if [ -z "$(git status --short)" ]; then echo "(clean)"; else git status --short; fi
