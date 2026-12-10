#!/usr/bin/env python3
"""命令行演示：输入车体 vx/vy/wz，打印四轮命令与饱和状态。"""

from __future__ import annotations

import argparse

from .kinematics import ChassisGeometry, MecanumModel
from .motor import MotorConfig


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--vx", type=float, default=0.10, help="前向 m/s")
    p.add_argument("--vy", type=float, default=0.0, help="左向 m/s")
    p.add_argument("--wz", type=float, default=0.0, help="逆时针 rad/s")
    p.add_argument("--wheel-radius", type=float, default=0.050)
    p.add_argument("--rpm", type=float, default=37.0)
    p.add_argument("--wheelbase", type=float, default=0.200)
    p.add_argument("--track", type=float, default=0.206)
    a = p.parse_args()
    g = ChassisGeometry(wheel_radius=a.wheel_radius, half_wheelbase=a.wheelbase / 2,
                        half_track=a.track / 2)
    m = MecanumModel(g, MotorConfig(nominal_rpm=a.rpm, wheel_radius=a.wheel_radius))
    cmd = m.solve(a.vx, a.vy, a.wz)
    print("order:", ["LF", "RF", "LR", "RR"])
    for name, lin, duty in zip(("LF", "RF", "LR", "RR"), cmd.wheel_linear_mps, cmd.duty):
        print(f"{name}: {lin:+.4f} m/s  duty={duty:+.3f}")
    print(f"saturated={cmd.saturated} scale={cmd.saturation_scale:.3f}")
    print(f"max_wheel={m.motor.max_wheel_linear:.4f} m/s")


if __name__ == "__main__":
    main()
