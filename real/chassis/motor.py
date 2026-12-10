"""JGB37-520 电机/轮径/编码器换算（纯算法，不依赖 GPIO/ROS）。

约定
----
- 轮速 ``wheel_linear_mps`` 为正时，轮子驱动车体朝车体 +x（前进）方向滚动；
- ``transmission_ratio`` = 轮子转数 / 电机输出轴转数（直连为 1.0，
  若同步带/齿轮减速则为 <1 的轮/电机比，注意不要乘反）；
- ``encoder_counts_per_wheel_rev`` 是**轮子转一圈**对应的有效计数
  （已经包含电机编码器 CPR × 四倍频 × 减速比；未知时保持 None，
  此时禁止用 ticks 做里程计，避免静默用错误常数）；
- 默认 ``nominal_rpm=37`` 来自用户提供的“12 V、37 转”，是否输出轴
  37 r/min 需要实物确认；若 37 是减速比，应改这里。
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class MotorConfig:
    """电机/轮子标定参数。所有长度单位为 m、时间单位为 s。"""

    nominal_rpm: float = 37.0
    wheel_radius: float = 0.040
    transmission_ratio: float = 1.0
    max_duty: float = 0.90
    encoder_counts_per_wheel_rev: float | None = None
    encoder_signs: tuple[int, int, int, int] = (1, 1, 1, 1)
    max_wheel_linear_mps: float | None = None

    def __post_init__(self) -> None:
        if self.nominal_rpm <= 0:
            raise ValueError("nominal_rpm 必须 > 0")
        if self.wheel_radius <= 0:
            raise ValueError("wheel_radius 必须 > 0")
        if not 0 < self.max_duty <= 1.0:
            raise ValueError("max_duty 必须在 (0, 1]")
        if self.transmission_ratio <= 0:
            raise ValueError("transmission_ratio 必须 > 0")
        if self.encoder_counts_per_wheel_rev is not None and self.encoder_counts_per_wheel_rev <= 0:
            raise ValueError("encoder_counts_per_wheel_rev 必须 > 0 或 None")
        for s in self.encoder_signs:
            if s not in (-1, 1):
                raise ValueError("encoder_signs 只能是 ±1")
        if self.max_wheel_linear_mps is not None and self.max_wheel_linear_mps <= 0:
            raise ValueError("max_wheel_linear_mps 必须 > 0 或 None")

    # ------------------------------------------------------------------ 速度
    @property
    def wheel_circumference(self) -> float:
        return 2.0 * math.pi * self.wheel_radius

    @property
    def max_wheel_linear(self) -> float:
        """按额定 RPM / max_duty / 传动比得到的轮缘线速度上限。"""
        if self.max_wheel_linear_mps is not None:
            return float(self.max_wheel_linear_mps)
        return (self.nominal_rpm * self.max_duty / 60.0) * self.wheel_circumference * self.transmission_ratio

    def wheel_linear_to_motor_rpm(self, wheel_linear_mps: float) -> float:
        return wheel_linear_mps / self.wheel_circumference * 60.0 / self.transmission_ratio

    def wheel_linear_to_duty(self, wheel_linear_mps: float) -> float:
        """轮缘线速度 → 有符号占空比（-1..1），不做饱和；由上层统一饱和。"""
        return self.wheel_linear_to_motor_rpm(wheel_linear_mps) / self.nominal_rpm

    def wheel_rad_s_to_linear(self, wheel_rad_s: float) -> float:
        return wheel_rad_s * self.wheel_radius

    def wheel_linear_to_rad_s(self, wheel_linear_mps: float) -> float:
        return wheel_linear_mps / self.wheel_radius

    # ------------------------------------------------------------------ 编码器
    def require_encoder(self) -> float:
        if self.encoder_counts_per_wheel_rev is None:
            raise ValueError(
                "encoder_counts_per_wheel_rev 未标定：禁止用编码器 ticks 计算里程计。"
                "先确认 JGB37-520 编码器类型、CPR、四倍频和减速比，再填此参数。"
            )
        return float(self.encoder_counts_per_wheel_rev)

    def wheel_travel_to_counts(self, wheel_travel_m: float, wheel_index: int = 0) -> float:
        """轮子实际滚动距离 → 编码器计数（带符号、按轮配置编码器方向）。"""
        if not 0 <= wheel_index < len(self.encoder_signs):
            raise IndexError("wheel_index 越界")
        counts_per_m = self.require_encoder() / self.wheel_circumference
        return wheel_travel_m * counts_per_m * self.encoder_signs[wheel_index]

    def counts_to_wheel_travel(self, delta_counts: float, wheel_index: int = 0) -> float:
        """编码器计数差 → 轮子滚动距离（带符号）。"""
        if not 0 <= wheel_index < len(self.encoder_signs):
            raise IndexError("wheel_index 越界")
        counts_per_m = self.require_encoder() / self.wheel_circumference
        return delta_counts / counts_per_m * self.encoder_signs[wheel_index]
