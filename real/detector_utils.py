"""现实路径二维检测的纯几何/回退辅助函数。

这些函数不依赖 ROS/OpenCV 采集，便于在 host 测试里直接验证坐标换算与
hub/五靶板回退逻辑；``real_detector_node.py`` 只做 I/O 与画图。
"""

from __future__ import annotations

import math


def full_resolution(x: float, y: float, r: float, inv_scale: float) -> tuple[float, float, float]:
    """把 Hough 缩放图坐标 ``(x, y, r)`` 还原到全分辨率。

    ``inv_scale`` 是 ``_hough_input()`` 返回的 ``1 / hough_scale``。
    """
    s = float(inv_scale)
    return float(x) * s, float(y) * s, float(r) * s


def hub_candidate_score(contrast: float, x: float, y: float, r: float,
                        last: tuple[float, float, float] | None) -> float:
    """候选圆打分；``x/y/r`` 与 ``last`` 必须都已是全分辨率坐标。"""
    score = float(contrast) + 0.2 * float(r)
    if last is not None:
        score -= 0.6 * math.hypot(float(x) - float(last[0]), float(y) - float(last[1]))
        score -= 0.3 * abs(float(r) - float(last[2]))
    return score


def resolve_hub(hub, plates, ring_ratio: float):
    """确定跟踪用 ``(cx, cy, hr)``。

    优先使用中心毂 Hough 结果 ``hub``；hub 失败但五靶板圆拟合 ``plates`` 成功时，
    用五靶圆拟合出的盘心/半径作为回退中心（把五靶环半径换算成近似 hub 半径，
    使后续 ``ring = hr * ring_ratio`` 约等于五靶环半径 ``pring``）；
    两者都失败才返回 ``None``。
    """
    if hub is not None:
        return hub
    if plates is None:
        return None
    (pcx, pcy, pring), _plate_list = plates
    ratio = max(0.8, float(ring_ratio))
    return (float(pcx), float(pcy), float(pring) / ratio)
