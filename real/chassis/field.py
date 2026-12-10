"""场地约束（来自 docs/10 FLD-01/FLD-13 与场地 URDF 外廓）。

外廓 5.0 × 4.5 m、护栏高 0.2 m / 厚 0.03 m；中央高地 2.8 × 2.293 m。
当前只实现**外廓安全矩形**；中央高地的可通行性/坡道属于路径规划，未确认前
不在运动层硬编码，避免把可爬坡误判为障碍。
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class FieldLimits:
    outer_length_m: float = 5.0
    outer_width_m: float = 4.5
    guardrail_height_m: float = 0.20
    guardrail_thickness_m: float = 0.03
    margin_m: float = 0.15
    enabled: bool = False

    def __post_init__(self) -> None:
        if self.outer_length_m <= 0 or self.outer_width_m <= 0:
            raise ValueError("场地尺寸必须 > 0")
        if self.guardrail_thickness_m < 0 or self.margin_m < 0:
            raise ValueError("护栏厚度/安全余量不能为负")

    @property
    def half_x(self) -> float:
        return max(0.0, 0.5 * self.outer_length_m - 0.5 * self.guardrail_thickness_m - self.margin_m)

    @property
    def half_y(self) -> float:
        return max(0.0, 0.5 * self.outer_width_m - 0.5 * self.guardrail_thickness_m - self.margin_m)

    def contains(self, x: float, y: float) -> bool:
        return -self.half_x <= x <= self.half_x and -self.half_y <= y <= self.half_y

    def clamp_step(self, x: float, y: float, dx: float, dy: float) -> tuple[float, float]:
        """把一步位移限制在场地安全矩形内；enabled=False 时不限制。"""
        if not self.enabled:
            return dx, dy
        nx, ny = x + dx, y + dy
        if nx < -self.half_x or nx > self.half_x:
            dx = -x + max(-self.half_x, min(self.half_x, nx))
        if ny < -self.half_y or ny > self.half_y:
            dy = -y + max(-self.half_y, min(self.half_y, ny))
        return dx, dy
