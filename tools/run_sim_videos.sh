#!/usr/bin/env bash
# 生成仿真路径的三段独立视频：
#   01_原始相机画面.mp4  仅仿真 + 相机话题（不启动检测/aimer，无任何叠加）
#   02_标注图视频.mp4    仿真 + camera_node + detector（不启动 aimer，无打靶动作）
#   03_打靶视频.mp4      由完整打靶流程单独录制（本脚本不生成，保留/另录）
#
# 用法：OUT_DIR=submission/raw/sim_videos tools/run_sim_videos.sh
# 说明：01/02 分两次运行同一仿真（固定阶段、无发弹）；02 仅检测标注，不执行打靶。
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/sim/robomini_sim/ros2_ws/install/setup.bash"
source "${REPO_ROOT}/vision/install/setup.bash"
set -u

OUT="${OUT_DIR:-${REPO_ROOT}/submission/raw/sim_videos}"
mkdir -p "${OUT}"
STAMP="$(date +%Y%m%d_%H%M%S)"
PART="${SIM_PARTITION:-rb27_simvideos_${STAMP}}"
SIDE="${SIM_SIDE:-blue}"

cleanup() {
  set +e
  [ -n "${VISION_PID:-}" ] && kill -INT "${VISION_PID}" 2>/dev/null
  [ -n "${SIM_PID:-}" ] && kill -INT "${SIM_PID}" 2>/dev/null
  sleep 2
  python3 - "${PART}" <<'PY' || true
import os, signal, sys
part = sys.argv[1]
for pid in os.listdir("/proc"):
    if not pid.isdigit():
        continue
    try:
        cmd = open(f"/proc/{pid}/cmdline", "rb").read().decode(errors="ignore")
        envs = open(f"/proc/{pid}/environ", "rb").read().decode(errors="ignore")
    except Exception:
        continue
    if ("gz sim" in cmd or "rune_referee" in cmd or "launcher_node" in cmd) and f"GZ_PARTITION={part}" in envs:
        try:
            os.kill(int(pid), signal.SIGKILL)
        except Exception:
            pass
PY
  pkill -f "tools/record_raw_video.py" 2>/dev/null || true
  pkill -f "tools/record_topic_video.py" 2>/dev/null || true
}
trap cleanup EXIT

echo "[sim-videos] 启动仿真 partition=${PART}"
ros2 launch robomini_sim sim.launch.py gui:=false side:="${SIDE}" control_mode:=auto \
  ammo_mode:=counting ammo_quota:=100 auto_advance:=true partition:="${PART}" \
  > "${OUT}/sim.log" 2>&1 &
SIM_PID=$!
sleep 12

# 将靶子切到旋转模式（不启动 aimer，因此只旋转、不发射）
echo "[sim-videos] 设置大能量机关旋转（仅旋转，无 aimer/发弹）"
timeout 10 ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode \
  "{mode: 'big', a: 0.95, omega: 1.95}" > "${OUT}/set_mode.log" 2>&1 || true
sleep 2

echo "[sim-videos] 01 原始相机画面（仅相机，无检测/无 aimer/无发弹）"
python3 "${REPO_ROOT}/tools/record_raw_video.py" --topic /camera/image_raw \
  --out "${OUT}/01_原始相机画面.mp4" --fps 30 --duration 15 \
  > "${OUT}/rec_01.log" 2>&1

echo "[sim-videos] 02 标注图（camera + detector，无 aimer）"
ros2 launch robomini_vision_bringup sim.launch.py side:="${SIDE}" enable_aimer:=false \
  annotate_mode:=lights \
  > "${OUT}/vision.log" 2>&1 &
VISION_PID=$!
sleep 8
python3 "${REPO_ROOT}/tools/record_topic_video.py" --topic /vision/annotated \
  --out "${OUT}/02_标注图视频.mp4" --fps 20 --duration 30 \
  > "${OUT}/rec_02.log" 2>&1

echo "[sim-videos] 完成: ${OUT}/01_原始相机画面.mp4, ${OUT}/02_标注图视频.mp4"
