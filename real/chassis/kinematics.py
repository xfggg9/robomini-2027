"""四轮麦轮运动学（X 型布局，45° 辊子）。

车体坐标（ROS REP-103）：x 前、y 左、z 上。
URDF 车体（DiPan_1）是 SolidWorks 装配坐标：x 前、y 下、z 横向；
因此采用 ``x_body=x_urdf, y_body=-z_urdf, z_body=-y_urdf``。

由 ``zip_037_ZhengCheZhuangPei.urdf`` 的 DiPan→LunMaDaZhiJia 关节原点得到：
    LF = (+0.100, +0.103)  (URDF LunMaDaZhiJia_3, z=-0.103)
    RF = (+0.100, -0.103)  (URDF LunMaDaZhiJia_6, z=+0.103)
    LR = (-0.100, +0.103)  (URDF LunMaDaZhiJia_4, z=-0.103)
    RR = (-0.100, -0.103)  (URDF LunMaDaZhiJia_5, z=+0.103)
即轴距 0.200 m、轮距 0.206 m；这是**轮马达支架关节原点**，
URDF 未导入麦轮网格，所以轮心/接地点仍有制造/装配偏差，需实车复测。

逆解系数使用官方/生态的 ±1（45° 辊子），**不乘 cos45°**：
    v_LF = vx - vy - k·wz
    v_RF = vx + vy + k·wz
    v_LR = vx + vy - k·wz
    v_RR = vx - vy + k·wz
其中 k = half_wheelbase + half_track，v_i 为轮缘线速度（正=前进）。
正解用同一矩阵的伪逆，手写公式避免额外依赖。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

from .motor import MotorConfig

WHEEL_NAMES: tuple[str, str, str, str] = ("LF", "RF", "LR", "RR")


@dataclass(frozen=True)
class Wheel:
    name: str
    x: float
    y: float
    urdf_link: str


def default_wheels() -> tuple[Wheel, Wheel, Wheel, Wheel]:
    """URDF 标称安装位置（相对 DiPan 几何中心，车体 y 左）。"""
    return (
        Wheel("LF", +0.100, +0.103, "LunMaDaZhiJia_3"),
        Wheel("RF", +0.100, -0.103, "LunMaDaZhiJia_6"),
        Wheel("LR", -0.100, +0.103, "LunMaDaZhiJia_4"),
        Wheel("RR", -0.100, -0.103, "LunMaDaZhiJia_5"),
    )


@dataclass(frozen=True)
class ChassisGeometry:
    wheel_radius: float = 0.050
    half_wheelbase: float = 0.100
    half_track: float = 0.103
    layout: str = "X"
    wheels: tuple[Wheel, Wheel, Wheel, Wheel] = default_wheels()

    def __post_init__(self) -> None:
        if self.wheel_radius <= 0:
            raise ValueError("wheel_radius 必须 > 0")
        if self.half_wheelbase <= 0 or self.half_track <= 0:
            raise ValueError("half_wheelbase / half_track 必须 > 0")
        if self.layout.upper() not in ("X", "O"):
            raise ValueError("layout 只能是 X 或 O")
        if tuple(w.name for w in self.wheels) != WHEEL_NAMES:
            raise ValueError(f"wheels 必须按 {WHEEL_NAMES} 顺序")

    @property
    def k(self) -> float:
        return self.half_wheelbase + self.half_track

    @property
    def wheelbase(self) -> float:
        return 2.0 * self.half_wheelbase

    @property
    def track(self) -> float:
        return 2.0 * self.half_track

    def inverse_wheel_speeds(self, vx: float, vy: float, wz: float) -> tuple[float, float, float, float]:
        """车体速度 [m/s, m/s, rad/s] → 四个轮缘线速度 [m/s]。

        X 型：四轮**左/右镜像**布置；O 型只是把同侧前后轮对调符号，
        本实现保留 O 型显式分支，未在实车验证前不自动切换。
        """
        k = self.k
        if self.layout.upper() == "X":
            return (
                vx - vy - k * wz,
                vx + vy + k * wz,
                vx + vy - k * wz,
                vx - vy + k * wz,
            )
        # O 型（辊子布置相反）：只翻转同侧前后轮的组合项
        return (
            vx - vy + k * wz,
            vx + vy - k * wz,
            vx + vy + k * wz,
            vx - vy - k * wz,
        )

    def forward_body_velocity(self, wheel_linear_mps: Sequence[float]) -> tuple[float, float, float]:
        """四轮轮缘线速度 → 车体 [vx, vy, wz]。"""
        if len(wheel_linear_mps) != 4:
            raise ValueError("需要 4 个轮速")
        lf, rf, lr, rr = (float(v) for v in wheel_linear_mps)
        vx = 0.25 * (lf + rf + lr + rr)
        vy = 0.25 * (-lf + rf + lr - rr)
        wz = (-lf + rf - lr + rr) / (4.0 * self.k)
        return vx, vy, wz


@dataclass(frozen=True)
class WheelCommand:
    """一次逆解结果（给执行器/电机的完整命令）。"""

    wheel_linear_mps: tuple[float, float, float, float]
    wheel_rad_s: tuple[float, float, float, float]
    duty: tuple[float, float, float, float]
    saturation_scale: float
    saturated: bool
    requested: tuple[float, float, float]


class MecanumModel:
    """几何 + 电机参数；负责逆解、轮级等比饱和、正解。"""

    def __init__(self, geometry: ChassisGeometry | None = None, motor: MotorConfig | None = None) -> None:
        self.geometry = geometry or ChassisGeometry()
        self.motor = motor or MotorConfig(
            nominal_rpm=37.0,
            wheel_radius=self.geometry.wheel_radius,
        )
        if abs(self.motor.wheel_radius - self.geometry.wheel_radius) > 1e-9:
            raise ValueError("MotorConfig.wheel_radius 与 ChassisGeometry.wheel_radius 不一致")

    def solve(self, vx: float, vy: float, wz: float) -> WheelCommand:
        """车体速度 → 轮速/占空比；超限时**四轮同比例缩放**。"""
        raw = self.geometry.inverse_wheel_speeds(float(vx), float(vy), float(wz))
        peak = max(abs(v) for v in raw)
        max_wheel = self.motor.max_wheel_linear
        scale = 1.0
        if peak > max_wheel > 0:
            scale = max_wheel / peak
        wheel_linear = tuple(v * scale for v in raw)
        wheel_rad_s = tuple(self.motor.wheel_linear_to_rad_s(v) for v in wheel_linear)
        duty = tuple(self.motor.wheel_linear_to_duty(v) for v in wheel_linear)
        return WheelCommand(
            wheel_linear_mps=wheel_linear,
            wheel_rad_s=wheel_rad_s,
            duty=duty,
            saturation_scale=scale,
            saturated=scale < 1.0,
            requested=(float(vx), float(vy), float(wz)),
        )

    def forward(self, wheel_linear_mps: Sequence[float]) -> tuple[float, float, float]:
        return self.geometry.forward_body_velocity(wheel_linear_mps)

    def forward_from_duty(self, duty: Sequence[float]) -> tuple[float, float, float]:
        if len(duty) != 4:
            raise ValueError("需要 4 个 duty")
        # duty → 轮速（不饱和的反变换；仅用于调试/反馈校验）
        wheel_linear = tuple(
            float(d) * self.motor.nominal_rpm / 60.0 *
            self.motor.wheel_circumference * self.motor.transmission_ratio
            for d in duty
        )
        return self.forward(wheel_linear)
