#!/usr/bin/env bash
# 启动视觉三节点（仿真已单独启动时）。环境变量：SIM_SIDE。
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${REPO_ROOT}/tools/ros_env.sh"
exec ros2 launch robomini_vision_bringup sim.launch.py side:="${SIM_SIDE:-blue}"
