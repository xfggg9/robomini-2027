#!/usr/bin/env bash
# 一键：仿真 + 视觉 + 录制证据（bag + 屏幕输出）。Ctrl-C 结束。
# 环境变量：SIM_SIDE(blue) SIM_PARTITION(rb27_demo) AMMO_QUOTA(100) RECORD(1/0)
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${REPO_ROOT}/tools/ros_env.sh"
SIDE="${SIM_SIDE:-blue}"
PARTITION="${SIM_PARTITION:-rb27_demo}"
AMMO_QUOTA="${AMMO_QUOTA:-100}"
RECORD="${RECORD:-1}"
EVID="$(date +%Y%m%d_%H%M%S)"
mkdir -p "${REPO_ROOT}/evidence/bags" "${REPO_ROOT}/evidence/logs"
if [ "${RECORD}" = "1" ]; then
  ros2 bag record -o "${REPO_ROOT}/evidence/bags/run_${EVID}" \
    /camera/image_raw /gimbal_to_vision /vision_to_gimbal /vision/rune_detection \
    /vision/aim_status /rune/state /rune/hit /score >"${REPO_ROOT}/evidence/logs/bag_${EVID}.log" 2>&1 &
  BAG_PID=$!
  echo "[demo] 录制中 → evidence/bags/run_${EVID}"
fi
trap 'kill ${BAG_PID:-0} 2>/dev/null || true' EXIT
ros2 launch robomini_vision_bringup demo.launch.py \
  side:="${SIDE}" partition:="${PARTITION}" ammo_mode:=counting ammo_quota:="${AMMO_QUOTA}"
