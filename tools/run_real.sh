#!/usr/bin/env bash
# 现实相机路径：打开外置 OV9281 黑白相机并实时显示真实画面；启动检测后显示标注图。
# 不启动 Gazebo、不启动云台/舵机/发射/弹道/火控，也不自动录像（由你自行录制）。
#
# 用法:
#   tools/run_real.sh                          # 默认 LRCP V720P 的 by-id，1280×720@60，开真实画面+标注窗口
#   CAMERA_DEVICE=/dev/v4l/by-id/... tools/run_real.sh
#   DISPLAY_WINDOW=false SHOW_ANNOTATED=true tools/run_real.sh   # 无真实画面窗口，仅标注窗口
#   DISPLAY_WINDOW=false SHOW_ANNOTATED=false tools/run_real.sh  # 仅发布话题（远程查看）
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# 默认用外置 LRCP V720P 的稳定 by-id，避免 /dev/videoN 编号变化后误开内置相机。
DEVICE="${CAMERA_DEVICE:-/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0}"
if [[ "${DEVICE}" == /* && ! -e "${DEVICE}" ]]; then
  echo "[real] 错误: 相机设备不存在: ${DEVICE}" >&2
  echo "[real] 请确认外置 LRCP V720P 已插入，或用 CAMERA_DEVICE 指定设备（如 /dev/v4l/by-id/...）。" >&2
  if command -v v4l2-ctl >/dev/null 2>&1; then
    echo "[real] 当前 v4l2-ctl --list-devices：" >&2
    v4l2-ctl --list-devices >&2 || true
  fi
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/sim/robomini_sim/ros2_ws/install/setup.bash"   # robomini_interfaces（消息类型）
source "${REPO_ROOT}/vision/install/setup.bash"
set -u

DISPLAY_WINDOW="${DISPLAY_WINDOW:-true}"
SHOW_ANNOTATED="${SHOW_ANNOTATED:-true}"

echo "[real] device=${DEVICE} display=${DISPLAY_WINDOW} show_annotated=${SHOW_ANNOTATED} (mono OV9281)"
echo "[real] 只启动：真实相机 + 检测节点（+标注显示）；不启动仿真/云台/发射"
exec ros2 launch "${REPO_ROOT}/real/launch/real.launch.py" \
  device:="${DEVICE}" \
  display:="${DISPLAY_WINDOW}" \
  show_annotated:="${SHOW_ANNOTATED}"
