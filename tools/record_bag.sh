#!/usr/bin/env bash
# 录制指定话题。用法：tools/record_bag.sh <输出名>
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${REPO_ROOT}/tools/ros_env.sh"
NAME="${1:-run_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "${REPO_ROOT}/evidence/bags"
exec ros2 bag record -o "${REPO_ROOT}/evidence/bags/${NAME}" \
  /camera/image_raw /gimbal_to_vision /vision_to_gimbal /vision/rune_detection \
  /vision/aim_status /rune/state /rune/hit /score
