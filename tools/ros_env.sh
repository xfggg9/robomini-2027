#!/usr/bin/env bash
# 供其它脚本 source：加载 ROS 2、仿真 underlay 与 vision overlay。
# 用法：source tools/ros_env.sh
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/sim/robomini_sim/ros2_ws/install/setup.bash"
if [ -f "${REPO_ROOT}/vision/install/setup.bash" ]; then
  source "${REPO_ROOT}/vision/install/setup.bash"
fi
export REPO_ROOT
