#!/usr/bin/env bash
# 中期考核证据采集：仿真 + 视觉三节点 + 标注/录像/演示叠加 + 自动评测 + 状态快照。
#
# 用法:
#   tools/run_evidence.sh                        # 默认 90 s，输出 evidence/runs/<时间戳>/
#   OUT_DIR=submission/raw DURATION=90 tools/run_evidence.sh
#   DURATION=60 SIDE=blue AMMO_QUOTA=200 SIM_PARTITION=demo2 ROS_DOMAIN_ID=207 tools/run_evidence.sh
#
# 输出（OUT_DIR 下，默认已 gitignore）:
#   demo.log                仿真+三节点完整日志（含裁判「有效命中/阶段/轮完成」）
#   annotated/*.png         第①题标注帧（5 Hz）
#   videos/03_打靶视频.mp4     四阶段打靶全程原始相机画面（30 fps，无叠加/文字）
# 注意：01_原始相机画面 / 02_标注图视频 不由本脚本生成；
#       请用 tools/run_sim_videos.sh 单独录制（不含 aimer/发弹）。
#   eval.json / eval.md     评测指标
#   score.txt / rune.txt / status.txt  终态快照
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u  # 部分 ROS setup.bash 在 set -u 下会因未定义变量失败
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/sim/robomini_sim/ros2_ws/install/setup.bash"
source "${REPO_ROOT}/vision/install/setup.bash"
set -u

STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${OUT_DIR:-${REPO_ROOT}/evidence/runs/${STAMP}}"
mkdir -p "${OUT}/annotated" "${OUT}/videos"
DURATION="${DURATION:-90}"
SIDE="${SIDE:-blue}"
PART="${SIM_PARTITION:-rb27_evidence_${STAMP}}"
QUOTA="${AMMO_QUOTA:-200}"
RECORD_VIDEOS="${RECORD_VIDEOS:-1}"
echo "[evidence] OUT=${OUT} side=${SIDE} partition=${PART} duration=${DURATION}s quota=${QUOTA} videos=${RECORD_VIDEOS}"

ros2 launch robomini_vision_bringup demo.launch.py \
  side:="${SIDE}" partition:="${PART}" ammo_mode:=counting ammo_quota:="${QUOTA}" \
  annotated_dir:="${OUT}/annotated" annotated_save_rate:=5.0 annotate_mode:="${ANNOTATE_MODE:-lights}" \
  record_mp4:=false record_dir:="${OUT}/videos" \
  > "${OUT}/demo.log" 2>&1 &
DEMO=$!

cleanup() {
  kill -INT "${DEMO}" 2>/dev/null || true
  sleep 3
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
  pkill -f "vision/install/robomini_vision/lib/robomini_vision/" 2>/dev/null || true
  pkill -f "tools/record_topic_video.py" 2>/dev/null || true
  pkill -f "tools/record_raw_video.py" 2>/dev/null || true
}
trap cleanup EXIT

sleep 12

# 复位裁判状态机到 fixed 阶段（不影响仿真世界），保证四阶段从固定靶开始完整录制。
# 说明：算法节点在录制前已启动并完成预热，复位后重新锁定目标。
if [ "${RESET_AT_START:-1}" = "1" ]; then
  timeout 8 ros2 service call /rune/reset std_srvs/srv/Trigger "{}" > "${OUT}/reset.log" 2>&1 || true
  sleep 1
fi

if [ "${RECORD_VIDEOS}" = "1" ]; then
  REC_DURATION=$(( DURATION - 4 ))
  # 本脚本只录「打靶视频」（完整仿真流程）。
  # 01 原始相机画面 / 02 标注图视频 由 tools/run_sim_videos.sh 单独运行（无 aimer、无发弹），
  # 避免把打靶过程混入相机/标注证据。
  python3 "${REPO_ROOT}/tools/record_raw_video.py" --topic /camera/image_raw \
    --out "${OUT}/videos/03_打靶视频.mp4" --fps 30 --duration "${REC_DURATION}" \
    > "${OUT}/rec_raw_long.log" 2>&1 &
fi

if [ "${SKIP_EVAL:-0}" = "1" ]; then
  # 只录视频时：等待录制完成（减少 CPU 竞争，保证帧率）
  sleep $(( DURATION + 2 ))
else
  python3 "${REPO_ROOT}/tools/eval/eval_run.py" --duration "${DURATION}" \
    --out "${OUT}/eval.json" > "${OUT}/eval.md" 2>&1 || true
fi

for topic in score rune status; do
  case "${topic}" in
    score) t=/score ;;
    rune) t=/rune/state ;;
    status) t=/vision/aim_status ;;
  esac
  timeout 8 ros2 topic echo --once "${t}" > "${OUT}/${topic}.txt" 2>&1 || true
done

echo "[evidence] 完成: ${OUT}"
echo "[evidence] 判读: grep -E '阶段/轮完成|有效命中|命中无效' ${OUT}/demo.log"
ls -lh "${OUT}/videos" 2>/dev/null || true
