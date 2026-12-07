"""纯函数单元测试：几何投影/反投影、弹道、预测、火控（不依赖 ROS/Gazebo）。

运行：cd vision && colcon test --packages-select robomini_vision
或：pytest vision/src/robomini_vision/test
"""

import math

import numpy as np
import pytest

from robomini_vision.common.geometry import default_geometry, wrap_pi
from robomini_vision.ballistic.solver import solve_aim
from robomini_vision.predictor.rune_predictor import TARGET_STEP, RunePredictor
from robomini_vision.fire_control.fire_controller import COOLDOWN, FIRE, IDLE, TRACK, FireController


# ---------------------------------------------------------------- 几何
@pytest.mark.parametrize("side", ["blue", "red"])
def test_projection_roundtrip(side):
    geom = default_geometry(side)
    for theta in np.linspace(-math.pi, math.pi, 17):
        for yaw, pitch in [(0.0, 0.0), (0.2, 0.1), (-0.3, 0.3)]:
            point = geom.target_center(theta)
            uv = geom.project(point, yaw, pitch)
            if uv is None:
                continue
            back = geom.backproject_to_rune_plane(uv[0], uv[1], yaw, pitch)
            assert back is not None
            assert float(np.linalg.norm(back - point)) < 2e-3


@pytest.mark.parametrize("side", ["blue", "red"])
def test_muzzle_kinematics(side):
    geom = default_geometry(side)
    forward = geom.forward_xy
    m0 = geom.muzzle(0.0, 0.0)
    m1 = geom.muzzle(0.0, 0.0)
    assert np.allclose(m0, m1)
    # yaw = 0 时枪口位于本方初始朝向一侧（蓝 +Y、红 −Y）
    assert (m0[1] - geom.launcher_xy[1]) * forward[1] > 0


def test_yaw_sign_convention():
    geom = default_geometry("blue")
    # 蓝方：yaw>0 时枪口从 +Y 转向 −X
    p = geom.muzzle(math.radians(30.0), 0.0)
    assert p[0] < -1e-3
    # 红方镜像
    red = default_geometry("red")
    p_red = red.muzzle(math.radians(30.0), 0.0)
    assert p_red[0] > 1e-3


# ---------------------------------------------------------------- 弹道
@pytest.mark.parametrize("side", ["blue", "red"])
def test_ballistic_hits_target(side):
    geom = default_geometry(side)
    speed = geom.bullet_speed
    for theta in [-2.0, -0.8, 0.0, 1.1, 2.4]:
        target = geom.target_center(theta)
        yaw, pitch, flight = geom.solve_ballistic(target, speed=speed)
        muzzle = geom.muzzle(yaw, pitch)
        # 无空气阻力抛体解析验证：水平方向匀速、垂直方向自由落体
        direction = np.array([math.sin(yaw) * geom.forward_xy[1], math.cos(yaw) * geom.forward_xy[1], 0.0])
        d = target - muzzle
        horizontal = math.hypot(d[0], d[1])
        t = flight
        # 世界系水平方向单位向量（由 yaw 决定，直接取枪口指向）
        r = geom.rotation(yaw, pitch)
        barrel = r @ np.array([0.0, 1.0, 0.0])
        pos = muzzle + barrel * speed * t
        pos = pos + np.array([0.0, 0.0, -0.5 * geom.gravity * t * t])
        assert float(np.linalg.norm(pos - target)) < 5e-3


def test_aim_solution_limits():
    geom = default_geometry("blue")
    sol = solve_aim(geom, geom.target_center(0.0))
    assert sol.valid
    assert geom.pitch_min <= sol.pitch <= geom.pitch_max


# ---------------------------------------------------------------- 预测
def _feed(theta_fn, t0=100.0, dur=2.5, hz=30.0, slot_jumps=True):
    pred = RunePredictor()
    n = int(dur * hz)
    for i in range(n):
        t = t0 + i / hz
        theta = theta_fn(t - t0)
        if slot_jumps and i % 45 == 17:            # 模拟 3 s 换靶：叠加 72° 整数倍
            theta += TARGET_STEP * 2
        pred.update(t, wrap_pi(theta))
    return pred, t0 + (n - 1) / hz


def test_predict_static():
    pred, now = _feed(lambda tau: 0.7, slot_jumps=True)
    res = pred.predict(now, 0.3)
    assert res.ok and res.mode == "static"
    assert abs(res.theta - 0.7) < 0.02


def test_predict_constant():
    omega = math.pi / 3.0
    pred, now = _feed(lambda tau: 0.3 + omega * tau)
    res = pred.predict(now, 0.3)
    assert res.ok and res.mode == "constant"
    assert abs(res.theta - (0.3 + omega * (2.5 - 1 / 30 + 0.3))) < 0.05
    assert abs(abs(res.omega) - omega) < 0.15


def test_predict_sine():
    a, omega, b = 0.9, 1.95, 2.090 - 0.9
    theta_fn = lambda tau: 0.4 + b * tau - (a / omega) * math.cos(omega * tau)  # noqa: E731
    pred, now = _feed(theta_fn)
    res = pred.predict(now, 0.3)
    assert res.ok and res.mode == "sine"
    expected = theta_fn((2.5 - 1 / 30) + 0.3)
    assert abs(res.theta - expected) < 0.05
    assert pred.sample_count > 50


# ---------------------------------------------------------------- 火控
def test_fire_controller_single_shot_and_hit():
    fc = FireController(hit_timeout=0.5, cooldown=0.3, max_retry=2)
    assert fc.state == IDLE
    fc.update(0.0, True, 0)
    assert fc.state == TRACK
    fc.update(0.05, True, 0)
    assert fc.can_fire(0.1, aim_ok=True, stable=True, mode_ok=True)
    fc.fire(0.1, active_count=0)
    assert fc.state == FIRE
    # FIRE 状态禁止再开火
    assert not fc.can_fire(0.2, True, True, True)
    ev = fc.update(0.3, True, active_count=1)      # active_count +1 → 命中
    assert ev.hit and fc.hits == 1 and fc.state == COOLDOWN
    fc.update(0.62, True, 1)
    assert fc.state == TRACK


def test_fire_controller_timeout_retry_then_idle():
    fc = FireController(hit_timeout=0.2, cooldown=0.3, max_retry=1)
    fc.update(0.0, True, 0)
    fc.fire(0.1, active_count=0)
    fc.update(0.4, True, 0)                        # 超时 → 重试
    assert fc.state == TRACK
    fc.fire(0.5, active_count=0)
    fc.update(0.8, True, 0)                        # 再次超时 → 超过 max_retry → IDLE
    assert fc.state == IDLE
    assert fc.misses == 2
