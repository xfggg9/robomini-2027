"""L298N 逻辑映射（不直接操作 GPIO；GPIO 由下位机/树莓派 HAL 提供）。

注意：一片 L298N 只有 2 路 H 桥，4 个麦轮电机需要 **2 片 L298N**
（或另一块多路驱动板）。本文件只把“有符号占空比”转换成
``(IN1, IN2, PWM)`` 逻辑，具体引脚在真实 HAL 里绑定。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Protocol, Sequence


@dataclass(frozen=True)
class L298NChannel:
    wheel: str
    pwm_pin: str
    in1_pin: str
    in2_pin: str
    invert: bool = False

    def logic(self, duty: float) -> tuple[int, int, float]:
        """有符号 duty → (IN1, IN2, PWM 绝对值 0..1)。"""
        d = max(-1.0, min(1.0, float(duty)))
        if self.invert:
            d = -d
        pwm = abs(d)
        if pwm <= 1e-9:
            return 0, 0, 0.0
        return (1, 0, pwm) if d > 0 else (0, 1, pwm)


class WheelDriver(Protocol):
    def set_duties(self, duties: Mapping[str, float]) -> None: ...


@dataclass
class DryRunDriver:
    """只记录命令，用于无硬件时跑算法/回放。"""

    channels: tuple[L298NChannel, ...]
    last_logic: dict[str, tuple[int, int, float]]

    def __init__(self, channels: Sequence[L298NChannel]) -> None:
        self.channels = tuple(channels)
        self.last_logic = {}

    def set_duties(self, duties: Mapping[str, float]) -> None:
        missing = {c.wheel for c in self.channels} - set(duties)
        if missing:
            raise ValueError(f"缺少轮命令: {sorted(missing)}")
        self.last_logic = {c.wheel: c.logic(duties[c.wheel]) for c in self.channels}
