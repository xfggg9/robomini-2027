"""现实检测器纯逻辑测试：Hough 坐标换算、hub 打分与五靶板回退。"""

from __future__ import annotations

import pytest

from real.detector_utils import full_resolution, hub_candidate_score, resolve_hub


def test_full_resolution_scales_point_and_radius():
    assert full_resolution(100, 50, 10, 2.0) == pytest.approx((200.0, 100.0, 20.0))


def test_hub_score_compares_full_resolution_coordinates():
    last = (200.0, 100.0, 20.0)
    xf, yf, rf = full_resolution(100, 50, 10, 2.0)
    # 同一圆心/半径的零惩罚分数
    assert hub_candidate_score(30.0, xf, yf, rf, last) == pytest.approx(30.0 + 0.2 * 20.0)
    # 旧 bug：直接用缩放图坐标与全分辨率 last 比较，会被错误罚分
    wrong = hub_candidate_score(30.0, 100.0, 50.0, 10.0, last)
    assert wrong < hub_candidate_score(30.0, xf, yf, rf, last)
    # 离上一帧更远的候选分数更低
    near = hub_candidate_score(30.0, 200.0, 100.0, 20.0, last)
    far = hub_candidate_score(30.0, 260.0, 100.0, 20.0, last)
    assert far < near


def test_resolve_hub_prefers_hub_and_falls_back_to_plates():
    hub = (10.0, 20.0, 30.0)
    assert resolve_hub(hub, None, 2.5) == hub

    plates = ((100.0, 200.0, 150.0), [(0, 0, 0)] * 5)  # (盘心, 五靶环半径), 槽位列表
    fallback = resolve_hub(None, plates, 2.5)
    assert fallback == pytest.approx((100.0, 200.0, 60.0))
    # 后续 ring = hr * ring_ratio 应回到五靶环半径
    assert fallback[2] * 2.5 == pytest.approx(150.0)

    # 两者都失败才返回 None
    assert resolve_hub(None, None, 2.5) is None
    # ring_ratio 下限与 RealDiskTracker 一致（>=0.8）
    fallback2 = resolve_hub(None, plates, 0.05)
    assert fallback2[2] == pytest.approx(150.0 / 0.8)
