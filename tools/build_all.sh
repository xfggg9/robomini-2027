#!/usr/bin/env bash
# 构建 vision colcon 工作区（依赖仿真 underlay）。
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
if [ ! -f "${REPO_ROOT}/sim/robomini_sim/ros2_ws/install/setup.bash" ]; then
  echo "[build] 未发现仿真工作区，先构建 robomini_sim（首次约 3-8 分钟）"
  ( cd "${REPO_ROOT}/sim/robomini_sim" && TMPDIR="${TMPDIR:-/var/tmp}" bash scripts/build.sh )
fi
source "${REPO_ROOT}/sim/robomini_sim/ros2_ws/install/setup.bash"
cd "${REPO_ROOT}/vision"
colcon build --symlink-install --event-handlers console_direct+
echo "[build] 完成。新终端请 source vision/install/setup.bash 或 source tools/ros_env.sh"
