"""编码器里程计；有陀螺 yaw 时用陀螺航向，没有时用轮速积分。"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .kinematics import ChassisGeometry
from .motor import MotorConfig


@dataclass(frozen=True)
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Odometry:
    def __init__(self, geometry: ChassisGeometry, motor: MotorConfig | None = None,
                 pose: Pose2D | None = None) -> None:
        self.geometry = geometry
        self.motor = motor
        self.pose = pose or Pose2D()
        if self.motor is not None and abs(self.motor.wheel_radius - geometry.wheel_radius) > 1e-9:
            raise ValueError("MotorConfig.wheel_radius 与 ChassisGeometry.wheel_radius 不一致")

    def reset(self, pose: Pose2D | None = None) -> None:
        self.pose = pose or Pose2D()

    def update_from_wheel_travel(self, wheel_travel_m: tuple[float, float, float, float],
                                 dt: float, yaw_measured: float | None = None) -> Pose2D:
        if len(wheel_travel_m) != 4:
            raise ValueError("需要 4 个轮位移")
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("dt 必须是有限正数")
        wheel_linear = tuple(float(d) / dt for d in wheel_travel_m)
        vx, vy, wz = self.geometry.forward_body_velocity(wheel_linear)
        dtheta = wz * dt if yaw_measured is None else wrap_angle(float(yaw_measured) - self.pose.yaw)
        mid_yaw = self.pose.yaw + 0.5 * dtheta
        c, s = math.cos(mid_yaw), math.sin(mid_yaw)
        dx_world = (vx * c - vy * s) * dt
        dy_world = (vx * s + vy * c) * dt
        self.pose = Pose2D(
            self.pose.x + dx_world,
            self.pose.y + dy_world,
            wrap_angle(self.pose.yaw + dtheta),
        )
        return self.pose

    def update_from_counts(self, delta_counts: tuple[float, float, float, float],
                           dt: float, yaw_measured: float | None = None) -> Pose2D:
        if self.motor is None:
            raise ValueError("未提供 MotorConfig，无法由 ticks 计算里程计")
        if len(delta_counts) != 4:
            raise ValueError("需要 4 个编码器计数差")
        travel = tuple(
            self.motor.counts_to_wheel_travel(float(dc), i)
            for i, dc in enumerate(delta_counts)
        )
        return self.update_from_wheel_travel(travel, dt, yaw_measured)
