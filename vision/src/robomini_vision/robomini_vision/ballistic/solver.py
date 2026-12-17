"""弹道解算（M3.4）：重力补偿 + 飞行时间，接口与实车/仿真物理一致。

仿真弹丸无空气阻力（SIM-07 / SIM-16），因此解析抛体 + 二分即精确；
实车阶段可在此处替换为带二次阻力/马格努斯项的数值积分（保持同一接口）。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

from ..common.geometry import VisionGeometry

__all__ = ["AimSolution", "solve_aim"]


@dataclass
class AimSolution:
    valid: bool = False
    yaw: float = 0.0
    pitch: float = 0.0
    flight_time: float = 0.0
    clamped: bool = False


def solve_aim(
    geom: VisionGeometry,
    point: Sequence[float],
    bullet_speed: Optional[float] = None,
) -> AimSolution:
    """给定期望命中点，解算云台指令角（含重力补偿与限位裁剪）。"""
    yaw, pitch, flight, pitch_clamped = geom.solve_ballistic(point, speed=bullet_speed)
    sol = AimSolution()
    clamped_yaw = geom.clamp_yaw(yaw)
    clamped_pitch = geom.clamp_pitch(pitch)
    sol.clamped = (
        bool(pitch_clamped)
        or abs(clamped_yaw - yaw) > 1e-9
        or abs(clamped_pitch - pitch) > 1e-9
    )
    sol.yaw = clamped_yaw
    sol.pitch = clamped_pitch
    sol.flight_time = flight
    sol.valid = True
    return sol
