"""麦轮运动学/电机换算/里程计/场地边界 host 测试（不需要 ROS/GPIO）。"""

from __future__ import annotations

import math

import pytest

from real.chassis.controller import BodyLimits, ChassisController
from real.chassis.field import FieldLimits
from real.chassis.hal import DryRunDriver, L298NChannel
from real.chassis.kinematics import ChassisGeometry, MecanumModel, WHEEL_NAMES
from real.chassis.motor import MotorConfig
from real.chassis.odometry import Odometry, Pose2D


def make_model(**kw):
    g = ChassisGeometry(**{k: v for k, v in kw.items() if k in {"wheel_radius", "half_wheelbase", "half_track"}})
    m = MotorConfig(
        nominal_rpm=kw.get("nominal_rpm", 37.0),
        wheel_radius=g.wheel_radius,
        transmission_ratio=kw.get("transmission_ratio", 1.0),
        max_duty=kw.get("max_duty", 0.70),
        encoder_counts_per_wheel_rev=kw.get("encoder_counts_per_wheel_rev"),
    )
    return MecanumModel(g, m)


def test_geometry_matches_urdf_mounts():
    g = ChassisGeometry()
    assert g.wheelbase == pytest.approx(0.200)
    assert g.track == pytest.approx(0.206)
    assert tuple(w.name for w in g.wheels) == WHEEL_NAMES
    assert (g.wheels[0].x, g.wheels[0].y) == pytest.approx((0.100, 0.103))  # LF
    assert (g.wheels[1].x, g.wheels[1].y) == pytest.approx((0.100, -0.103))  # RF
    assert (g.wheels[2].x, g.wheels[2].y) == pytest.approx((-0.100, 0.103))  # LR
    assert (g.wheels[3].x, g.wheels[3].y) == pytest.approx((-0.100, -0.103))  # RR


def test_no_cos45_scale():
    # 官方 ±1 矩阵：纯前进时四轮轮缘速度 == 车体 vx，不是 0.707*vx
    m = make_model()
    cmd = m.solve(0.10, 0.0, 0.0)
    for v in cmd.wheel_linear_mps:
        assert v == pytest.approx(0.10, abs=1e-12)
    assert not cmd.saturated


def test_pure_vy_and_wz_patterns():
    m = make_model()
    # 纯左移：LF/RR 后退，RF/LR 前进
    cmd = m.solve(0.0, 0.10, 0.0)
    assert cmd.wheel_linear_mps == pytest.approx((-0.10, 0.10, 0.10, -0.10))
    # 纯逆时针：左侧后退，右侧前进
    k = m.geometry.k
    cmd = m.solve(0.0, 0.0, 0.10)
    assert cmd.wheel_linear_mps == pytest.approx((-k * 0.10, k * 0.10, -k * 0.10, k * 0.10))


def test_inverse_forward_roundtrip():
    m = make_model()
    requested = (0.050, 0.020, 0.100)
    cmd = m.solve(*requested)
    assert not cmd.saturated
    assert m.forward(cmd.wheel_linear_mps) == pytest.approx(requested, abs=1e-12)


def test_saturation_is_equal_ratio_and_preserves_direction():
    m = make_model(max_duty=1.0)
    cmd = m.solve(1.0, 0.3, 0.2)
    assert cmd.saturated
    assert max(abs(v) for v in cmd.wheel_linear_mps) == pytest.approx(m.motor.max_wheel_linear)
    # 缩放后仍满足同一车体速度方向
    f = m.forward(cmd.wheel_linear_mps)
    raw = m.geometry.inverse_wheel_speeds(1.0, 0.3, 0.2)
    raw_f = m.geometry.forward_body_velocity(raw)
    for a, b in zip(f, raw_f):
        assert a == pytest.approx(b * cmd.saturation_scale)


def test_motor_rpm_and_duty():
    m = make_model(max_duty=1.0)
    # 37 r/min、100 mm 轮、80% duty：轮缘最大 37*0.8/60*pi*0.10
    assert m.motor.max_wheel_linear == pytest.approx(37.0 / 60.0 * math.pi * 0.10)
    rpm = m.motor.wheel_linear_to_motor_rpm(0.10)
    assert rpm == pytest.approx(0.10 / (math.pi * 0.10) * 60.0)
    assert m.motor.wheel_linear_to_duty(0.10) == pytest.approx(rpm / 37.0)


def test_encoder_requires_calibration_and_converts():
    m = make_model(encoder_counts_per_wheel_rev=1320.0)
    # 轮周长 pi*0.10，1320 counts/rev
    travel = m.motor.counts_to_wheel_travel(1320.0, 0)
    assert travel == pytest.approx(math.pi * 0.10)
    counts = m.motor.wheel_travel_to_counts(math.pi * 0.10, 0)
    assert counts == pytest.approx(1320.0)
    with pytest.raises(ValueError):
        make_model(encoder_counts_per_wheel_rev=None).motor.counts_to_wheel_travel(1.0)


def test_odometry_forward_and_yaw():
    m = make_model()
    od = Odometry(m.geometry, m.motor)
    travel = (0.10, 0.10, 0.10, 0.10)
    p = od.update_from_wheel_travel(travel, dt=1.0)
    assert (p.x, p.y, p.yaw) == pytest.approx((0.10, 0.0, 0.0), abs=1e-12)

    # 纯逆时针原地转：四轮位移取逆解 wz=0.2 → 顺时针/逆时针检查
    wheel = m.geometry.inverse_wheel_speeds(0.0, 0.0, 0.2)
    p2 = OD = Odometry(m.geometry, m.motor)
    p2 = OD.update_from_wheel_travel(tuple(v * 1.0 for v in wheel), dt=1.0)
    assert p2.yaw == pytest.approx(0.2, abs=1e-12)
    assert p2.x == pytest.approx(0.0, abs=1e-12)
    assert p2.y == pytest.approx(0.0, abs=1e-12)


def test_odometry_uses_measured_yaw():
    m = make_model()
    od = Odometry(m.geometry, m.motor, Pose2D(1.0, 2.0, 0.0))
    od.update_from_wheel_travel((0.1, 0.1, 0.1, 0.1), dt=1.0, yaw_measured=math.pi / 2)
    assert od.pose.yaw == pytest.approx(math.pi / 2)


def test_field_safety_rectangle():
    f = FieldLimits(margin_m=0.15)
    assert f.half_x == pytest.approx(2.335)
    assert f.half_y == pytest.approx(2.085)
    assert f.contains(0.0, 0.0)
    assert not f.contains(2.34, 0.0)
    # 默认 disabled 不限制
    assert f.clamp_step(2.33, 0.0, 0.2, 0.0) == pytest.approx((0.2, 0.0))
    fe = FieldLimits(margin_m=0.15, enabled=True)
    dx, dy = fe.clamp_step(2.33, 0.0, 0.2, 0.0)
    assert 2.33 + dx == pytest.approx(fe.half_x)


def test_controller_accel_and_zero():
    m = make_model()
    c = ChassisController(m, BodyLimits(max_vx=0.1, max_vy=0.1, max_wz=0.5,
                                        max_accel=0.2, max_alpha=1.0, max_decel=0.4))
    cmd = c.command(0.1, 0.0, 0.0, dt=0.1)
    assert c.last_command[0] == pytest.approx(0.02)  # 0.2 m/s² * 0.1 s
    assert cmd.wheel_linear_mps[0] == pytest.approx(0.02)
    c.stop()
    assert c.last_command == (0.0, 0.0, 0.0)


def test_l298n_logic_and_dry_run():
    ch = L298NChannel("LF", "PA0", "PA1", "PA2")
    assert ch.logic(0.5) == (1, 0, 0.5)
    assert ch.logic(-0.4) == (0, 1, 0.4)
    assert ch.logic(0.0) == (0, 0, 0.0)
    drv = DryRunDriver([ch])
    drv.set_duties({"LF": -0.3})
    assert drv.last_logic["LF"] == (0, 1, 0.3)
