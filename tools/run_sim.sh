#!/usr/bin/env bash
# 启动仿真（无头）。环境变量：SIM_SIDE(blue/red) SIM_PARTITION(唯一) AMMO_QUOTA。
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/sim/robomini_sim/ros2_ws/install/setup.bash"
SIDE="${SIM_SIDE:-blue}"
PARTITION="${SIM_PARTITION:-rb27_$$}"
AMMO_QUOTA="${AMMO_QUOTA:-100}"
exec ros2 launch robomini_sim sim.launch.py \
  gui:=false side:="${SIDE}" control_mode:=auto ammo_mode:=counting \
  ammo_quota:="${AMMO_QUOTA}" auto_advance:=true partition:="${PARTITION}"
