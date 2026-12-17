"""M3.2 灯效识别单测（不依赖仿真 / ROS，纯合成图）。

运行::

    source /opt/ros/jazzy/setup.bash   # 仅为了一致的 Python 环境（本文件不 import rclpy）
    python3 -m pytest vision/src/robomini_vision/test/test_detector.py -v

覆盖：HSV mask（蓝/红、场地蓝线排除）、连通域灯条过滤、距离聚类、
像素反投影→极角→槽位投影闭环、states 判定（pending/active/off）、
时间去抖与 coasting、槽位循环移位。
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import cv2
import numpy as np

_PKG_ROOT = Path(__file__).resolve().parents[1]  # vision/src/robomini_vision
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from robomini_vision.common.geometry import TARGET_STEP, default_geometry  # noqa: E402
from robomini_vision.detector.detection import (  # noqa: E402
    TARGET_ACTIVE,
    TARGET_OFF,
    TARGET_PENDING,
    Bar,
    DetectionTracker,
    DetectorParams,
    FrameDetection,
    RuneDetector,
    cluster_bars,
    find_bars,
    hsv_mask,
    rotate_states,
)

#: 发光灯条的仿真 RGB≈(0, 159, 255) → BGR(255, 159, 0)，H≈101
_LIT_BLUE_BGR = (255, 159, 0)
#: 红方发光灯条 RGB≈(255, 20, 13) → BGR(13, 20, 255)，H≈0/179
_LIT_RED_BGR = (13, 20, 255)

_YAW = 0.0
_PITCH = 0.2317  # 对准能量机关轴心，五靶全部在视野内
_SIZE = (1280, 720)


def _params(**kwargs) -> DetectorParams:
    base = dict(side="blue")
    base.update(kwargs)
    return DetectorParams(**base)


def _detector(**kwargs) -> RuneDetector:
    params = _params(**kwargs)
    return RuneDetector(params, default_geometry(params.side))


# ---------------------------------------------------------------------------
# 1) HSV mask / 连通域 / 聚类
# ---------------------------------------------------------------------------
def test_hsv_mask_blue_finds_four_bars_and_rejects_field_line():
    img = np.zeros((240, 320, 3), dtype=np.uint8)
    # 灯条：RGB≈(0,159,255) 的蓝色发光块
    for cx, cy in ((90, 90), (150, 90), (90, 150), (150, 150)):
        cv2.rectangle(img, (cx - 10, cy - 5), (cx + 10, cy + 5), _LIT_BLUE_BGR, -1)
    # 场地蓝线：纯蓝 BGR(255,0,0)，H=120，应被上界 112 排除
    cv2.line(img, (10, 220), (310, 220), (255, 0, 0), 3)

    params = _params()
    mask = hsv_mask(img, params.hsv_ranges(), params.morph_kernel)
    bars = find_bars(mask, params)
    assert len(bars) == 4, f"应检出 4 根灯条，实际 {len(bars)}"
    assert all(bar.area >= params.bar_area_min for bar in bars)
    clusters = cluster_bars(bars, params.cluster_distance)
    assert len(clusters) == 1
    assert clusters[0].count == 4
    # 场地蓝线不应产生任何 mask 亮像元
    assert int(mask[215:225, 10:310].max()) == 0


def test_hsv_mask_red_uses_two_hue_segments():
    img = np.zeros((120, 160, 3), dtype=np.uint8)
    cv2.rectangle(img, (30, 40), (60, 60), _LIT_RED_BGR, -1)      # H≈0
    cv2.rectangle(img, (100, 40), (130, 60), (60, 13, 255), -1)   # 偏 H≈179
    params = _params(side="red")
    params.bar_area_min = 20
    mask = hsv_mask(img, params.hsv_ranges(), params.morph_kernel)
    bars = find_bars(mask, params)
    assert len(bars) == 2, f"红方两段 HSV 区间应各找到一根灯条，实际 {len(bars)}"


def test_find_bars_filters_noise_and_long_lines():
    params = _params()
    img = np.zeros((200, 200, 3), dtype=np.uint8)
    cv2.rectangle(img, (10, 10), (13, 13), _LIT_BLUE_BGR, -1)          # 面积 16 < 25 → 噪声
    cv2.line(img, (0, 100), (199, 100), _LIT_BLUE_BGR, 1)              # 细长线 → 长宽比过滤
    cv2.rectangle(img, (80, 80), (100, 90), _LIT_BLUE_BGR, -1)         # 正常灯条
    mask = hsv_mask(img, params.hsv_ranges(), params.morph_kernel)
    bars = find_bars(mask, params)
    assert len(bars) == 1, f"只应保留 1 根正常灯条，实际 {[b.area for b in bars]}"


def test_cluster_bars_splits_far_apart_bars():
    bars = [Bar(100, 100, 200, 20, 10, 0), Bar(120, 105, 200, 20, 10, 0),
            Bar(110, 130, 200, 20, 10, 0), Bar(500, 400, 200, 20, 10, 0)]
    clusters = cluster_bars(bars, 100.0)
    assert len(clusters) == 2
    assert clusters[0].count == 3 and clusters[1].count == 1


def test_rotate_states_cyclic_shift():
    assert rotate_states([1, 0, 0, 0, 0], 0) == [1, 0, 0, 0, 0]
    assert rotate_states([1, 0, 0, 0, 0], 1) == [0, 1, 0, 0, 0]
    assert rotate_states([1, 2, 0, 0, 0], -1) == [2, 0, 0, 0, 1]


# ---------------------------------------------------------------------------
# 2) 合成整帧：几何闭环 + 三态判定
# ---------------------------------------------------------------------------
def _draw_bar(img: np.ndarray, u: float, v: float, color, half_len: int = 5, radius: int = 9) -> None:
    """在像素位置画一根「灯条」（实心圆，面积/长宽比满足过滤器）。"""
    cv2.circle(img, (int(round(u)), int(round(v))), radius, color, -1, cv2.LINE_AA)


def _synthetic_frame(states_by_theta, color=_LIT_BLUE_BGR):
    """按几何投影画一帧：``states_by_theta`` = {θ: 0/1/2}，按灯态画 0/4/2 根灯条。"""
    geom = default_geometry("blue")
    img = np.full((_SIZE[1], _SIZE[0], 3), 40, dtype=np.uint8)
    for theta, state in states_by_theta.items():
        center = geom.target_center(theta)
        bar_dirs = []
        if state == TARGET_PENDING:      # 4 条全亮（径向 + 切向）
            bar_dirs = [0, 180, 90, -90]
        elif state == TARGET_ACTIVE:     # 仅 2 条切向亮
            bar_dirs = [90, -90]
        for dang in bar_dirs:
            bar3d = center + 0.0475 * np.array([
                math.cos(theta + math.radians(dang)), 0.0, math.sin(theta + math.radians(dang))
            ])
            proj = geom.project(bar3d, _YAW, _PITCH)
            assert proj is not None
            _draw_bar(img, proj[0], proj[1], color)
    return img, geom


def test_detect_states_pending_active_off():
    geom = default_geometry("blue")
    thetas = geom.slot_thetas(0.0)          # fixed 阶段 hub=0 的五靶极角
    pending_theta = thetas[3]
    active_theta = thetas[1]
    all_states = {th: TARGET_OFF for th in thetas}
    all_states[pending_theta] = TARGET_PENDING
    all_states[active_theta] = TARGET_ACTIVE
    img, geom = _synthetic_frame(all_states)

    detector = _detector()
    frame = detector.detect(img, _YAW, _PITCH)

    assert frame.pending_valid, f"应检出 pending 靶，实际 bars={len(frame.bars)} ratios={frame.slot_ratios}"
    assert frame.pending_index == 0
    assert frame.pending_bars >= 3

    # pending 中心 ≈ 待激活靶中心投影；θ 误差小
    expected_uv = geom.project(geom.target_center(pending_theta), _YAW, _PITCH)
    assert abs(frame.pending_center[0] - expected_uv[0]) < 8.0
    assert abs(frame.pending_center[1] - expected_uv[1]) < 8.0
    assert abs(frame.pending_theta - pending_theta) < 0.03, f"θ 误差 {frame.pending_theta - pending_theta:.4f}"

    # 槽位角集合应与五靶角集合一致，状态：1 个 PENDING、1 个 ACTIVE、3 个 OFF
    slot_theta_deg = sorted(round(math.degrees(th), 1) for th in frame.thetas)
    target_theta_deg = sorted(round(math.degrees(th), 1) for th in thetas)
    assert slot_theta_deg == target_theta_deg, f"{slot_theta_deg} != {target_theta_deg}"
    assert sorted(frame.states) == [TARGET_OFF, TARGET_OFF, TARGET_OFF, TARGET_PENDING, TARGET_ACTIVE]
    assert sum(1 for s in frame.states if s == TARGET_ACTIVE) == 1
    assert frame.slot_ratios[0] > _params().slot_lit_ratio_pending, f"pending 亮比 {frame.slot_ratios[0]:.3f}"
    off_ratios = [frame.slot_ratios[k] for k, s in enumerate(frame.states) if s == TARGET_OFF]
    assert all(r < _params().slot_lit_ratio_active for r in off_ratios), off_ratios
    assert 0.35 <= frame.confidence <= 1.0


def test_detect_dark_frame_gives_no_pending():
    detector = _detector()
    img = np.full((_SIZE[1], _SIZE[0], 3), 40, dtype=np.uint8)
    frame = detector.detect(img, _YAW, _PITCH)
    assert not frame.pending_valid
    assert frame.states == [TARGET_OFF] * 5
    assert frame.confidence < 0.35


def test_detect_uses_half_scale_consistently():
    geom = default_geometry("blue")
    thetas = geom.slot_thetas(0.0)
    all_states = {th: TARGET_OFF for th in thetas}
    all_states[thetas[3]] = TARGET_PENDING
    img, _ = _synthetic_frame(all_states)

    full = _detector(detect_scale=1.0).detect(img, _YAW, _PITCH)
    half = _detector(detect_scale=0.5).detect(img, _YAW, _PITCH)
    assert full.pending_valid and half.pending_valid
    assert abs(full.pending_center[0] - half.pending_center[0]) < 4.0
    assert abs(full.pending_center[1] - half.pending_center[1]) < 4.0
    assert full.states == half.states


# ---------------------------------------------------------------------------
# 3) 时间去抖 / coasting
# ---------------------------------------------------------------------------
def _fake_frame(pending: bool, theta: float = 0.0, phase: float = 0.0,
                states=None, confidence: float = 0.9) -> FrameDetection:
    st = states or ([TARGET_PENDING] + [TARGET_OFF] * 4 if pending else [TARGET_OFF] * 5)
    return FrameDetection(
        states=list(st),
        pending_valid=pending,
        pending_index=0 if pending else 255,
        pending_center=(600.0, 300.0) if pending else (float("nan"), float("nan")),
        pending_theta=theta if pending else None,
        pending_bars=4 if pending else 0,
        slot_centers=[float(i) for i in range(10)],
        thetas=[float(phase + k * TARGET_STEP) for k in range(5)],
        slot_ratios=[0.11, 0.0, 0.0, 0.0, 0.0],
        phase=phase,
        confidence=confidence,
        image_size=_SIZE,
    )


def test_tracker_debounces_pending():
    tracker = DetectionTracker(_detector())
    for i in range(2):
        out = tracker.update(_fake_frame(True))
        assert not out.pending_valid, f"第 {i + 1} 帧不应有效（debounce=3）"
        assert out.mode in ("SEARCH", "LOST")
    out = tracker.update(_fake_frame(True))
    assert out.pending_valid, "连续 3 帧后应有效"
    assert out.mode == "PENDING"
    assert out.states[0] == TARGET_PENDING
    assert out.active_count == 0


def test_tracker_coasts_then_drops_after_max_lost():
    params = _params(max_lost_frames=15, coast_confidence_decay=0.55)
    tracker = DetectionTracker(RuneDetector(params, default_geometry("blue")))
    for _ in range(3):
        out = tracker.update(_fake_frame(True))
    assert out.pending_valid
    base_conf = out.confidence

    # 丢 1 帧：仍有效（coasting），confidence 衰减
    lost = _fake_frame(False, phase=0.0)
    lost.thetas = [float(k * TARGET_STEP) for k in range(5)]
    out = tracker.update(lost)
    assert out.pending_valid
    assert out.mode == "COAST"
    assert out.confidence < base_conf

    # 连续丢失 2 帧后置信度应低于火控门限 0.35
    out = tracker.update(lost)
    assert out.pending_valid and out.confidence < 0.35

    # 超过 max_lost_frames → 判无效
    for _ in range(params.max_lost_frames):
        out = tracker.update(lost)
    assert not out.pending_valid
    assert out.pending_index == 255
    assert out.mode in ("SEARCH", "LOST")


def test_tracker_slot_shift_maps_active_to_correct_slot():
    """相位 -72° 换靶后，旧 slot2 的 ACTIVE 应映射到新 slot3（新槽位 k = 旧槽位 k+shift）。"""
    detector = _detector()
    tracker = DetectionTracker(detector)
    # 3 帧稳定：slot0=pending，slot2=active
    states = [TARGET_PENDING, TARGET_OFF, TARGET_ACTIVE, TARGET_OFF, TARGET_OFF]
    for _ in range(3):
        out = tracker.update(_fake_frame(True, theta=0.0, phase=0.0, states=states))
    assert out.states[2] == TARGET_ACTIVE and out.active_count == 1

    # 相位整体 -72°（换到下一靶，旧 pending 转 OFF，新 pending 在 slot0），
    # 原 slot2 的 ACTIVE 目标现在应在 slot3
    delta = -TARGET_STEP
    shifted = [TARGET_PENDING, TARGET_OFF, TARGET_OFF, TARGET_ACTIVE, TARGET_OFF]
    # 换靶首帧 pending 尚未重新去抖，仍要按正确方向搬移旧 ACTIVE（不能落到 slot1）
    out = tracker.update(_fake_frame(True, theta=delta, phase=delta, states=shifted))
    assert out.states[3] == TARGET_ACTIVE, out.states
    assert out.states[1] != TARGET_ACTIVE, out.states
    for _ in range(2):
        out = tracker.update(_fake_frame(True, theta=delta, phase=delta, states=shifted))
    assert out.pending_valid
    assert out.states[0] == TARGET_PENDING
    assert out.active_count == 1
    assert out.states.count(TARGET_ACTIVE) == 1
    assert out.states[3] == TARGET_ACTIVE


def test_tracker_pending_generation_only_changes_on_new_target():
    """同一 pending 随机关连续旋转不换代次；换靶/重捕后才递增。"""
    tracker = DetectionTracker(_detector())
    out = None
    for _ in range(3):
        out = tracker.update(_fake_frame(True, theta=0.0, phase=0.0))
    assert out.pending_valid
    gen0 = out.pending_generation

    # 连续旋转：每帧极角 +0.08 rad，仍属同一 pending 靶，代次不变
    theta = 0.0
    for _ in range(8):
        theta += 0.08
        out = tracker.update(_fake_frame(True, theta=theta, phase=theta))
        assert out.pending_valid
        assert out.pending_generation == gen0

    # 换靶：极角跳 72°，需重新去抖 3 帧后才接受新目标并递增代次
    new_theta = theta + TARGET_STEP
    out = tracker.update(_fake_frame(True, theta=new_theta, phase=new_theta))
    assert not out.pending_valid
    out = tracker.update(_fake_frame(True, theta=new_theta, phase=new_theta))
    assert not out.pending_valid
    out = tracker.update(_fake_frame(True, theta=new_theta, phase=new_theta))
    assert out.pending_valid
    assert out.pending_generation == gen0 + 1

    # 同一新目标继续旋转：代次保持
    out = tracker.update(_fake_frame(True, theta=new_theta + 0.05, phase=new_theta + 0.05))
    assert out.pending_valid and out.pending_generation == gen0 + 1


def test_tracker_pending_generation_after_loss_and_reacquire():
    params = _params(max_lost_frames=3)
    tracker = DetectionTracker(RuneDetector(params, default_geometry("blue")))
    for _ in range(3):
        out = tracker.update(_fake_frame(True, theta=0.0, phase=0.0))
    gen0 = out.pending_generation
    lost = _fake_frame(False, phase=0.0)
    for _ in range(params.max_lost_frames + 1):
        out = tracker.update(lost)
    assert not out.pending_valid

    # 旧轨迹已丢弃后重新捕获（即使位置相同）视为新代次
    for _ in range(3):
        out = tracker.update(_fake_frame(True, theta=0.0, phase=0.0))
    assert out.pending_valid
    assert out.pending_generation == gen0 + 1
