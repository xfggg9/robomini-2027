"""车体速度限幅/加速度限制，然后调用麦轮模型。"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .kinematics import MecanumModel, WheelCommand


@dataclass(frozen=True)
class BodyLimits:
    max_vx: float = 0.155
    max_vy: float = 0.155
    max_wz: float = 0.70
    max_accel: float = 0.40
    max_alpha: float = 2.00
    max_decel: float = 0.60

    def __post_init__(self) -> None:
        for name in ("max_vx", "max_vy", "max_wz", "max_accel", "max_alpha", "max_decel"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} 必须 > 0")


def _clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


def _slew(current: float, target: float, accel: float, dt: float) -> float:
    step = accel * dt
    if target > current:
        return min(target, current + step)
    return max(target, current - step)


class ChassisController:
    """带加速度限制的车体速度控制器；无反馈时只做开环命令整形。"""

    def __init__(self, model: MecanumModel, limits: BodyLimits | None = None) -> None:
        self.model = model
        self.limits = limits or BodyLimits(
            max_vx=model.motor.max_wheel_linear,
            max_vy=model.motor.max_wheel_linear,
            max_wz=model.motor.max_wheel_linear / model.geometry.k,
            max_accel=0.40,
            max_alpha=2.00,
            max_decel=0.60,
        )
        self._last = (0.0, 0.0, 0.0)

    @property
    def last_command(self) -> tuple[float, float, float]:
        return self._last

    def stop(self) -> WheelCommand:
        self._last = (0.0, 0.0, 0.0)
        return self.model.solve(0.0, 0.0, 0.0)

    def command(self, vx: float, vy: float, wz: float, dt: float) -> WheelCommand:
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("dt 必须是有限正数")
        tx = _clamp(float(vx), self.limits.max_vx)
        ty = _clamp(float(vy), self.limits.max_vy)
        tw = _clamp(float(wz), self.limits.max_wz)
        last = self._last
        # 目标绝对速度低于当前速度时按减速度限制，否则按加速度限制
        ax = self.limits.max_decel if abs(tx) < abs(last[0]) else self.limits.max_accel
        ay = self.limits.max_decel if abs(ty) < abs(last[1]) else self.limits.max_accel
        aw = self.limits.max_alpha
        cmd = (
            _slew(last[0], tx, ax, dt),
            _slew(last[1], ty, ay, dt),
            _slew(last[2], tw, aw, dt),
        )
        self._last = cmd
        return self.model.solve(*cmd)
