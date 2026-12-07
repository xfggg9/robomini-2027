"""云台瞄准控制（M3.6）：位置目标 + 速度前馈 + 限幅 + 对准判定。

仿真侧伺服律（launcher 插件）：``v = clamp(Kp·err + v_ff, ±v_max)``，位置目标语义；
实车下位机采用同一接口（见 docs/20-接口协议.md），因此本模块只产出指令、不关心底层。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..common.geometry import VisionGeometry, wrap_pi

__all__ = ["GimbalCommand", "GimbalController"]


@dataclass
class GimbalCommand:
    """一条云台指令（对应 robomini_interfaces/VisionToGimbal）。"""

    yaw: float = 0.0
    pitch: float = 0.0
    yaw_vel: float = 0.0
    pitch_vel: float = 0.0
    yaw_acc: float = 0.0
    pitch_acc: float = 0.0


class GimbalController:
    """把目标角转成下发指令；负责限幅与对准判据。"""

    def __init__(self, geom: VisionGeometry, max_feedforward: float = 6.0) -> None:
        self.geom = geom
        self.max_feedforward = float(max_feedforward)
        self.last_command = GimbalCommand()

    # ------------------------------------------------------------------ 指令
    def make_command(
        self,
        target_yaw: float,
        target_pitch: float,
        ff_yaw: float = 0.0,
        ff_pitch: float = 0.0,
    ) -> GimbalCommand:
        cmd = GimbalCommand()
        cmd.yaw = self.geom.clamp_yaw(target_yaw)
        cmd.pitch = self.geom.clamp_pitch(target_pitch)
        cmd.yaw_vel = max(-self.max_feedforward, min(self.max_feedforward, float(ff_yaw)))
        cmd.pitch_vel = max(-self.max_feedforward, min(self.max_feedforward, float(ff_pitch)))
        self.last_command = cmd
        return cmd

    # ------------------------------------------------------------------ 判据
    @staticmethod
    def angle_error(target: float, current: float) -> float:
        """目标角与实测角之差（归一化到 (-π, π]）。"""
        return wrap_pi(float(target) - float(current))

    def aligned(
        self,
        target_yaw: float,
        target_pitch: float,
        current_yaw: float,
        current_pitch: float,
        tolerance: float,
    ) -> tuple:
        """返回 ``(是否对准, 误差 yaw, 误差 pitch)``。"""
        err_yaw = self.angle_error(target_yaw, current_yaw)
        err_pitch = float(target_pitch) - float(current_pitch)
        ok = abs(err_yaw) <= tolerance and abs(err_pitch) <= tolerance
        return ok, err_yaw, err_pitch

    @staticmethod
    def rate_limited(current: float, target: float, max_rate: float, dt: float) -> float:
        """按最大角速度限幅（用于实车软限速；仿真侧伺服自带限速）。"""
        if dt <= 0.0:
            return current
        delta = target - current
        limit = max_rate * dt
        return current + max(-limit, min(limit, delta))

    @staticmethod
    def yaw_of_rate(omega_theta: float) -> float:
        """靶极角角速度 → 云台 yaw 角速度的符号换算（蓝方 yaw 与 θ 反相）。

        蓝方: yaw = atan2(-dx, dy)，靶心随 θ 增大向 −X 移动 → dyaw/dθ = −1；
        红方镜像 → +1。用几何系数表达，避免硬编码分支。
        """
        return -float(omega_theta)
