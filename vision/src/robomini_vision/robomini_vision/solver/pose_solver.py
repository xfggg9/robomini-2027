"""靶位姿解算（M3.3）：像素 → 靶面平面 3D → 靶心位置 / 极角 / 距离。

原理：能量机关五靶安装在同一竖直平面（世界系 y = axis_y），靶面法向朝本方。
相机与枪管同向、内参与云台角已知，单目射线与该平面求交即可稳定得到靶心 3D，
不需要 PnP（PnP 仅在需要靶面姿态时才必要，而本赛事靶面姿态由几何先验已知）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from ..common.geometry import VisionGeometry

__all__ = ["TargetSolution", "solve_target"]


@dataclass
class TargetSolution:
    """一次待激活靶解算结果。"""

    valid: bool = False
    theta: float = 0.0            # 靶心极角（世界系 X-Z，rad）
    point: np.ndarray = None      # 靶心世界坐标（已吸附到五靶圆上）
    raw_point: np.ndarray = None  # 平面求交原始点
    distance: float = 0.0         # 枪口到靶心距离（m）
    yaw: float = 0.0              # 指向靶心所需云台 yaw（rad）
    pitch: float = 0.0            # 指向靶心所需云台 pitch（rad，含重力补偿）
    flight_time: float = 0.0      # 弹丸飞行时间（s）

    def as_dict(self) -> dict:
        return {
            "valid": self.valid,
            "theta": self.theta,
            "distance": self.distance,
            "yaw": self.yaw,
            "pitch": self.pitch,
            "flight_time": self.flight_time,
        }


def solve_target(
    geom: VisionGeometry,
    u: float,
    v: float,
    gimbal_yaw: float,
    gimbal_pitch: float,
    bullet_speed: Optional[float] = None,
) -> TargetSolution:
    """由待激活靶中心像素与云台实测角解算靶心与瞄准角。

    :param u, v: 待激活靶中心像素坐标
    :param gimbal_yaw, gimbal_pitch: 当前云台实测角（rad）
    :param bullet_speed: 弹速（m/s），None 用几何默认值
    """
    sol = TargetSolution()
    raw = geom.backproject_to_rune_plane(u, v, gimbal_yaw, gimbal_pitch)
    if raw is None:
        return sol
    theta = geom.theta_of_point(raw)
    point = geom.target_center(theta)
    # 反投影点与靶心圆的理论位置偏差（检测误差检核，超出半块靶板则拒绝）
    if float(np.linalg.norm(raw - point)) > geom.plate_size:
        return sol
    muzzle = geom.muzzle(gimbal_yaw, gimbal_pitch)
    distance = float(np.linalg.norm(point - muzzle))
    if not (0.3 < distance < 8.0):
        return sol
    yaw, pitch, flight = geom.solve_ballistic(point, speed=bullet_speed)
    if abs(yaw) > geom.yaw_limit or not (geom.pitch_min <= pitch <= geom.pitch_max):
        return sol
    sol.valid = True
    sol.theta = theta
    sol.point = point
    sol.raw_point = raw
    sol.distance = distance
    sol.yaw = yaw
    sol.pitch = pitch
    sol.flight_time = flight
    return sol
