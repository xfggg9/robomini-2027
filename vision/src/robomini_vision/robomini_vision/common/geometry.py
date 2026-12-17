"""ROBOMINI 场地 / 云台 / 能量机关几何与弹道（纯 Python，无 ROS 依赖）。

坐标与单位约定（详见 docs/20-接口协议.md）：

* 世界系 W：右手系，x/y 水平、z 向上，单位 m / rad。
* 云台系 G（pitch_link）：x 右、y 前（枪管方向）、z 上；
  世界方向 ``R = Rz(base_yaw + yaw) · Rx(pitch)``，蓝方 ``base_yaw = 0``、红方 ``base_yaw = π``。
* 相机系 C：光轴 = 枪管方向；成像 ``u = cx + f·x/y``、``v = cy − f·z/y``（x/y/z 为 G 系分量）。
* 接口 yaw：``yaw = 0`` 指向本方（蓝 +Y、红 −Y）；从上方看逆时针为正。

所有默认常量来自仿真环境实测（``SIM-*``）；实车必须按 ``docs/10-参数总表.md`` 重标。
参数通过 :class:`VisionGeometry` 实例注入，禁止在业务代码里硬编码尺寸。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

import numpy as np

__all__ = [
    "SIDES",
    "TARGET_COUNT",
    "VisionGeometry",
    "wrap_pi",
    "rot_z",
    "rot_x",
    "rotation",
    "default_geometry",
]

SIDES = ("blue", "red")

#: 每侧靶位数（规则手册 §4.5：五靶等角分布）
TARGET_COUNT = 5

#: 相邻靶位夹角（rad）
TARGET_STEP = 2.0 * math.pi / TARGET_COUNT


def wrap_pi(angle: float) -> float:
    """把角度归一化到 (-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def rot_z(angle: float) -> np.ndarray:
    """绕 +Z 旋转矩阵。"""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def rot_x(angle: float) -> np.ndarray:
    """绕 +X 旋转矩阵。"""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=float)


@dataclass
class VisionGeometry:
    """一侧（红/蓝）的云台-靶-相机几何。

    默认值 = 仿真环境（可被 ``docs/10`` 参数覆盖）。
    """

    side: str = "blue"

    # ---- 发射架安装（FLD-02 / SIM-06）----
    launcher_xy: tuple = (0.0, -2.07)      # 云台台面中心（世界系 x, y）
    table_z: float = 0.31                  # 云台台面高度 m
    pivot_dz: float = 0.3293               # 枪口回转等效点相对台面高度（0.6393 - 0.31）

    # ---- 枪口 / 相机安装（SIM-05，相对 pitch_link 的 G 系分量）----
    muzzle_offset: tuple = (0.0, 0.0946, -0.1441)
    camera_from_muzzle: tuple = (0.0, -0.059, 0.075)  # 相机在枪口“高 7.5 cm、后 5.9 cm”
    muzzle_forward: float = 0.025          # 出膛点沿枪管方向的额外前移（插件 muzzle_offset）

    # ---- 云台限位（SIM-04）----
    yaw_limit: float = math.pi / 2.0
    pitch_min: float = math.radians(-10.0)
    pitch_max: float = math.radians(45.0)

    # ---- 相机内参（SIM-02）----
    fx: float = 1108.51
    fy: float = 1108.51
    cx: float = 640.0
    cy: float = 360.0
    width: int = 1280
    height: int = 720

    # ---- 能量机关几何（FLD-04/05/06）----
    axis: tuple = (0.0, -0.116, 0.928)     # 靶盘轴心（世界系）
    target_radius: float = 0.350
    plate_size: float = 0.195
    plate_thickness: float = 0.022
    base_angles_deg: tuple = (
        -121.504, -49.504, 22.496, 94.496, 166.496
    )

    # ---- 弹丸与物理（SIM-07 / SIM-12 / FLD-16）----
    bullet_speed: float = 12.0
    gravity: float = 9.81
    ball_radius: float = 0.020
    ball_mass: float = 0.0027

    # ---- 派生量（初始化时计算）----
    base_yaw: float = field(init=False)
    base_angles: np.ndarray = field(init=False)

    def __post_init__(self) -> None:
        if self.side not in SIDES:
            raise ValueError(f"side 必须是 {SIDES}，收到 {self.side!r}")
        self.base_yaw = 0.0 if self.side == "blue" else math.pi
        self.base_angles = np.radians(np.asarray(self.base_angles_deg, dtype=float))

    # ------------------------------------------------------------------ 基本量
    @property
    def pivot(self) -> np.ndarray:
        """云台枪口等效回转点（世界系）。"""
        return np.array([self.launcher_xy[0], self.launcher_xy[1], self.table_z + self.pivot_dz])

    @property
    def forward_xy(self) -> tuple:
        """yaw = 0 时枪管方向的水平分量。"""
        return (0.0, 1.0) if self.side == "blue" else (0.0, -1.0)

    @property
    def target_plane_y(self) -> float:
        """靶板中心平面 y（世界系）。"""
        return float(self.axis[1])

    # ------------------------------------------------------------------ 旋转
    def rotation(self, yaw: float, pitch: float) -> np.ndarray:
        """世界方向 ← G 系方向的旋转矩阵：``Rz(base_yaw + yaw) · Rx(pitch)``。"""
        return rot_z(self.base_yaw + float(yaw)) @ rot_x(float(pitch))

    # ------------------------------------------------------------------ 枪口 / 相机
    def muzzle(self, yaw: float, pitch: float) -> np.ndarray:
        """枪口世界坐标（含 0.025 m 沿枪管前移，与仿真插件一致）。"""
        r = self.rotation(yaw, pitch)
        offset = np.asarray(self.muzzle_offset, dtype=float)
        offset = offset + np.array([0.0, self.muzzle_forward, 0.0])
        return self.pivot + r @ offset

    def camera_center(self, yaw: float, pitch: float) -> np.ndarray:
        """相机光心世界坐标。"""
        r = self.rotation(yaw, pitch)
        offset = np.asarray(self.muzzle_offset, dtype=float) + np.asarray(
            self.camera_from_muzzle, dtype=float
        )
        return self.pivot + r @ offset

    # ------------------------------------------------------------------ 投影 / 反投影
    def project(self, point: Sequence[float], yaw: float, pitch: float) -> Optional[tuple]:
        """世界点 → 像素 (u, v)；在相机后方返回 None。"""
        r = self.rotation(yaw, pitch)
        p = r.T @ (np.asarray(point, dtype=float) - self.camera_center(yaw, pitch))
        if p[1] <= 1e-6:
            return None
        u = self.cx + self.fx * p[0] / p[1]
        v = self.cy - self.fy * p[2] / p[1]
        return float(u), float(v)

    def backproject_to_rune_plane(self, u: float, v: float, yaw: float, pitch: float) -> Optional[np.ndarray]:
        """像素 → 靶板平面（世界系 y = axis_y）上的三维点。

        靶板为平面且法向已知（朝本方），单目射线求交即可稳定解算，不需要 PnP。
        """
        r = self.rotation(yaw, pitch)
        d_g = np.array([(float(u) - self.cx) / self.fx, 1.0, -(float(v) - self.cy) / self.fy], dtype=float)
        d_g /= np.linalg.norm(d_g)
        d_w = r @ d_g
        cam = self.camera_center(yaw, pitch)
        if abs(d_w[1]) < 1e-6:
            return None
        t = (self.target_plane_y - cam[1]) / d_w[1]
        if t <= 0.0:
            return None
        return cam + t * d_w

    # ------------------------------------------------------------------ 靶位姿
    def theta_of_point(self, point: Sequence[float]) -> float:
        """世界点 → 极角 θ = atan2(z - az, x - ax)。"""
        p = np.asarray(point, dtype=float)
        return math.atan2(p[2] - self.axis[2], p[0] - self.axis[0])

    def target_center(self, theta: float) -> np.ndarray:
        """极角 θ 对应靶板中心（世界系）。"""
        return np.array(
            [
                self.axis[0] + self.target_radius * math.cos(float(theta)),
                self.axis[1],
                self.axis[2] + self.target_radius * math.sin(float(theta)),
            ]
        )

    def target_centers(self, hub_angle: float = 0.0) -> list:
        """hub 转角为 ``hub_angle`` 时五靶中心（下标即 tgt_<side>_<i>）。"""
        return [
            self.target_center(float(theta0 - hub_angle)) for theta0 in self.base_angles
        ]

    def slot_thetas(self, hub_angle: float = 0.0) -> list:
        """hub 转角为 ``hub_angle`` 时五靶极角（同仿真 ``target_angles``）。"""
        return [wrap_pi(float(theta0 - hub_angle)) for theta0 in self.base_angles]

    # ------------------------------------------------------------------ 云台角
    def yaw_from_delta(self, dx: float, dy: float) -> float:
        """世界水平位移 → 接口 yaw。"""
        fx, fy = self.forward_xy
        return math.atan2(fx * dy - fy * dx, fx * dx + fy * dy)

    def yaw_pitch_to_point(self, point: Sequence[float], from_yaw: float = 0.0, from_pitch: float = 0.0) -> tuple:
        """由枪口（给定云台角）指向目标点的接口 yaw/pitch（不含重力补偿）。"""
        muzzle = self.muzzle(from_yaw, from_pitch)
        dx = float(point[0]) - muzzle[0]
        dy = float(point[1]) - muzzle[1]
        dz = float(point[2]) - muzzle[2]
        return self.yaw_from_delta(dx, dy), math.atan2(dz, math.hypot(dx, dy))

    # ------------------------------------------------------------------ 弹道
    def solve_ballistic(self, point: Sequence[float], speed: Optional[float] = None,
                        iteration: int = 4) -> tuple:
        """解算命中 ``point`` 所需 yaw / pitch / 飞行时间 / pitch 是否被限位。

        枪口位置随云台角变化，因此先按当前目标角迭代 4 次收敛枪口位置。
        :return: ``(yaw, pitch, flight_time, pitch_clamped)``，rad / rad / s / bool。
            ``pitch_clamped`` 表示目标超出俯仰可达范围、pitch 已被夹到限位；
            调用方应结合业务决定是否拒绝瞄准/开火。
        """
        v = float(self.bullet_speed if speed is None else speed)
        if v <= 0.0:
            raise ValueError("bullet_speed 必须为正")
        yaw = 0.0
        pitch = 0.0
        flight = 0.0
        pitch_clamped = False
        for _ in range(max(1, iteration)):
            muzzle = self.muzzle(yaw, pitch)
            dx = float(point[0]) - muzzle[0]
            dy = float(point[1]) - muzzle[1]
            dz = float(point[2]) - muzzle[2]
            d = math.hypot(dx, dy)
            yaw = self.yaw_from_delta(dx, dy)
            if d < 1e-6:
                pitch = self.pitch_max if dz > 0 else self.pitch_min
                flight = 0.0
                pitch_clamped = True
                break
            pitch, flight, pitch_clamped = self._ballistic_pitch(d, dz, v)
        return wrap_pi(yaw), float(pitch), float(flight), bool(pitch_clamped)

    def _ballistic_pitch(self, horizontal: float, dz: float, speed: float) -> tuple:
        """解 ``dz = d·tanθ − g·d²/(2v²cos²θ)``，返回 (pitch, flight_time, clamped)。"""

        def height_error(theta: float) -> float:
            c = math.cos(theta)
            return horizontal * math.tan(theta) - 0.5 * self.gravity * horizontal ** 2 / (
                speed * speed * c * c
            ) - dz

        lo, hi = self.pitch_min, self.pitch_max
        f_lo, f_hi = height_error(lo), height_error(hi)
        if f_lo > 0.0:
            theta = lo
            clamped = True
        elif f_hi < 0.0:
            theta = hi
            clamped = True
        else:
            clamped = False
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                if height_error(mid) < 0.0:
                    lo = mid
                else:
                    hi = mid
            theta = 0.5 * (lo + hi)
        flight = horizontal / max(1e-6, speed * math.cos(theta))
        return theta, flight, clamped

    # ------------------------------------------------------------------ 工具
    def clamp_yaw(self, yaw: float) -> float:
        return max(-self.yaw_limit, min(self.yaw_limit, wrap_pi(yaw)))

    def clamp_pitch(self, pitch: float) -> float:
        return max(self.pitch_min, min(self.pitch_max, float(pitch)))


def default_geometry(side: str = "blue") -> VisionGeometry:
    """返回仿真默认几何（红方镜像轴心与安装位）。"""
    if side == "blue":
        return VisionGeometry(side="blue")
    return VisionGeometry(
        side="red",
        launcher_xy=(0.0, 2.07),
        axis=(0.0, 0.116, 0.928),
        base_angles_deg=(-157.504, -85.504, -13.504, 58.496, 130.496),
    )
