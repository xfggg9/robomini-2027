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
        yaw, pitch, flight, _pitch_clamped = geom.solve_ballistic(target, speed=speed)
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


def test_aim_solution_marks_pitch_clamped():
    geom = default_geometry("blue")
    # 远高于俯仰上限的目标：解算结果应夹到限位，并明确标记 clamped。
    point = geom.target_center(0.0) + np.array([0.0, 0.0, 3.0])
    sol = solve_aim(geom, point)
    assert sol.valid and sol.clamped
    assert np.isclose(sol.pitch, geom.pitch_max)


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


@pytest.mark.parametrize("a,omega", [(0.9, 1.95), (1.045, 1.884)])
def test_predict_sine_theta_now_matches_current_phase(a, omega):
    """Sine model at τ=0 is c0+a_c (old code used c0, error up to a/ω≈31.7°)."""
    b = 2.090 - a
    theta_fn = lambda tau: 0.4 + b * tau - (a / omega) * math.cos(omega * tau)  # noqa: E731
    # Pick the sampling end so cos(ω·τ_now)=1, making |a_c|=a/ω maximal for this (a, ω).
    dur = 2.0 * math.pi / omega + 1.0 / 30.0
    pred, now = _feed(theta_fn, dur=dur, slot_jumps=False)
    res = pred.predict(now, 0.0)
    assert res.ok and res.mode == "sine"
    truth_now = theta_fn(now - 100.0)
    err = abs(wrap_pi(res.theta_now - truth_now))
    assert err < 0.03, f"theta_now error {err:.4f} rad (a={a}, omega={omega})"
    assert abs(wrap_pi(res.theta - truth_now)) < 0.03


@pytest.mark.parametrize("a,omega", [(0.9, 1.95), (1.045, 1.884)])
def test_sine_slot_mapping_stays_on_target_slot(a, omega):
    """aimer n_slot mapping must not jump a whole 72° slot under a boundary perturbation.

    With the old theta_now=c0, the worst-case |a_c|=a/ω already eats most of the
    half-slot (36°); adding 0.20 rad to the current measured angle rounds n_slot to
    a neighbouring slot and the aimer tracks a different physical target.
    """
    b = 2.090 - a
    theta_fn = lambda tau: 0.4 + b * tau - (a / omega) * math.cos(omega * tau)  # noqa: E731
    dur = 2.0 * math.pi / omega + 1.0 / 30.0
    pred, now = _feed(theta_fn, dur=dur, slot_jumps=False)
    tau_pred = 0.2
    res = pred.predict(now, tau_pred)
    assert res.ok and res.mode == "sine"
    truth_now = theta_fn(now - 100.0)
    truth_pred = theta_fn(now - 100.0 + tau_pred)
    for perturb in (0.0, -0.20):
        sol_theta = wrap_pi(truth_now + perturb)
        n_slot = round((sol_theta - res.theta_now) / TARGET_STEP)
        theta_use = res.theta + n_slot * TARGET_STEP
        assert abs(wrap_pi(theta_use - truth_pred)) < 0.2, (
            f"perturb={perturb} n_slot={n_slot} theta_use off by "
            f"{math.degrees(wrap_pi(theta_use - truth_pred)):.2f}°"
        )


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


def test_fire_controller_retry_budget_locks_same_generation():
    """同一 pending_generation：初始发弹 + max_retry 次重试后必须停止发弹。"""
    fc = FireController(hit_timeout=0.2, cooldown=0.3, max_retry=1)
    gen = 7
    fc.update(0.0, True, 0, target_generation=gen)
    assert fc.state == TRACK
    assert fc.fire(0.1, 0, theta=0.0)
    fc.update(0.4, True, 0, target_generation=gen)     # 超时 → 重试 1/1
    assert fc.state == TRACK
    assert fc.fire(0.5, 0, theta=0.0)
    ev = fc.update(0.8, True, 0, target_generation=gen)  # 超时 → 重试耗尽
    assert ev.state == IDLE and fc.misses == 2
    for t in (0.85, 0.9, 1.0, 1.5):
        ev = fc.update(t, True, 0, target_generation=gen)
        assert ev.state == IDLE, "同一代次不得重新进入 TRACK"
        assert not fc.can_fire(t + 0.01, True, True, True)
        assert not fc.fire(t + 0.02, 0)
    assert fc.shots == 2
    # 新 generation（换靶/新目标）→ 解除锁定
    ev = fc.update(2.0, True, 0, target_generation=gen + 1)
    assert ev.state == TRACK
    assert fc.fire(2.05, 0, theta=0.0)
    assert fc.shots == 3


def test_fire_controller_generation_change_is_not_miss():
    fc = FireController(hit_timeout=0.2, cooldown=0.3, max_retry=1)
    fc.update(0.0, True, 1, target_generation=3)
    assert fc.fire(0.1, 1, theta=0.0)
    ev = fc.update(0.25, True, 1, target_generation=3)
    assert ev.state == FIRE
    ev = fc.update(0.4, True, 1, target_generation=4)  # 已过 hit_timeout，但目标已被替换
    assert ev.state == TRACK
    assert fc.misses == 0 and fc.hits == 0 and not ev.miss and not ev.hit
    assert fc.can_fire(0.45, True, True, True)
    assert fc.fire(0.45, 1, theta=0.0)
    assert fc.shots == 2


def test_fire_controller_stage_reset_unlocks_exhausted_target():
    fc = FireController(hit_timeout=0.2, cooldown=0.3, max_retry=0)
    gen = 1
    fc.update(0.0, True, 4, target_generation=gen)
    assert fc.fire(0.1, 4, theta=0.0)
    ev = fc.update(0.4, True, 4, target_generation=gen)  # max_retry=0 → 首次超时即耗尽
    assert ev.state == IDLE
    ev = fc.update(0.45, True, 4, target_generation=gen)
    assert ev.state == IDLE, "active_count 未下降且代次未变，锁定应保持"
    # 阶段重置：灯态清空，active_count 4 → 0，同一代次也应解除锁定
    ev = fc.update(0.5, True, 0, target_generation=gen)
    assert ev.state == TRACK
