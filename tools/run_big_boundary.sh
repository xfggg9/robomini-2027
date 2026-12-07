#!/usr/bin/env bash
# 大能量机关参数边界组测试（规则 FLD-10 的 4 个 a/ω 角点，逐组命中 5 靶）。
#
# 用法:
#   tools/run_big_boundary.sh                       # 输出 evidence/runs/<时间戳>/
#   OUT_DIR=evidence/big_boundary tools/run_big_boundary.sh
#   DURATION 由 tools/big_boundary_test.py --timeout 控制（默认 45 s/组）
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/sim/robomini_sim/ros2_ws/install/setup.bash"
source "${REPO_ROOT}/vision/install/setup.bash"
set -u

STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${OUT_DIR:-${REPO_ROOT}/evidence/runs/big_boundary_${STAMP}}"
mkdir -p "${OUT}"
PART="${SIM_PARTITION:-rb27_boundary_${STAMP}}"
echo "[boundary] OUT=${OUT} partition=${PART}"

ros2 launch robomini_vision_bringup demo.launch.py \
  side:=blue partition:="${PART}" ammo_mode:=unlimited auto_advance:=false \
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
}
trap cleanup EXIT

sleep 12
python3 -u "${REPO_ROOT}/tools/big_boundary_test.py" --timeout 30 --settle 2.0 --out "${OUT}/big_boundary.json" | tee "${OUT}/big_boundary.md"
timeout 8 ros2 topic echo --once /score > "${OUT}/score.txt" 2>&1 || true

echo "[boundary] 完成: ${OUT}"
