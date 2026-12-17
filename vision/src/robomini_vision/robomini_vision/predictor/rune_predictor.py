"""运动预测（M3.5）：能量机关旋转靶的极角预测。

三种模式统一用「正弦模型」的线性参数形式：

    θ(t) = C + D·τ + A·cos(ω·τ) + B·sin(ω·τ)      （τ = t − t_ref）

* ``static``   —— 固定靶 / 随机固定靶：A≈B≈D≈0，取窗口均值；
* ``constant`` —— 小能量机关（π/3 rad/s）：ω 分量≈0，退化为线性 C + D·τ；
* ``sine``     —— 大能量机关（spd = a·sin(ωt) + b）：ω 在规则范围内网格搜索后线性最小二乘。

角度序列先按「72° 周期」做相位展开：换待激活靶时极角会跳变 72° 的整数倍，
展开后同一刚体的转动角连续，模型参数跨换靶保持有效。

设计约束：纯 Python/NumPy，无 ROS 依赖，可离线单测。
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

import numpy as np

__all__ = ["TARGET_STEP", "PredictionResult", "RunePredictor"]

#: 五靶等角间隔（rad）
TARGET_STEP = 2.0 * math.pi / 5.0

#: 规则允许的大符参数范围（R1 §5.5.2，见参数总表 FLD-10）
DEFAULT_OMEGA_MIN = 1.80
DEFAULT_OMEGA_MAX = 2.10


@dataclass
class PredictionResult:
    """一次预测结果。"""

    ok: bool = False
    mode: str = "unknown"
    theta: float = 0.0          # 预测时刻（t + tau）的极角（rad，展开值）
    theta_now: float = 0.0      # 当前时刻（模型 tau=0）的极角（展开值）
    omega: float = 0.0          # 估计角速度（rad/s，dθ/dt）
    residual: float = 0.0       # 模型残差（rad，RMSE）
    samples: int = 0

    def as_dict(self) -> dict:
        return {
            "ok": self.ok,
            "mode": self.mode,
            "theta": self.theta,
            "omega": self.omega,
            "residual": self.residual,
            "samples": self.samples,
        }


class RunePredictor:
    """能量机关转动预测器（在线拟合 + 外推）。"""

    def __init__(
        self,
        max_samples: int = 400,
        window_linear: float = 1.0,
        window_sine: float = 2.4,
        window_static: float = 0.8,
        static_ptp: float = 0.05,
        linear_rmse: float = 0.012,
        sine_gain: float = 0.65,
        omega_min: float = DEFAULT_OMEGA_MIN,
        omega_max: float = DEFAULT_OMEGA_MAX,
        omega_step: float = 0.005,
        max_rate: float = 3.4,
    ) -> None:
        self._samples: deque = deque(maxlen=max_samples)
        self.window_linear = float(window_linear)
        self.window_sine = float(window_sine)
        self.window_static = float(window_static)
        self.static_ptp = float(static_ptp)
        self.linear_rmse = float(linear_rmse)
        self.sine_gain = float(sine_gain)
        self.omega_min = float(omega_min)
        self.omega_max = float(omega_max)
        self.omega_step = float(omega_step)
        self.max_rate = float(max_rate)
        self._last_t: Optional[float] = None
        self._last_theta = 0.0

    # ------------------------------------------------------------------ 数据
    def reset(self) -> None:
        self._samples.clear()
        self._last_t = None

    def update(self, t: float, theta: float) -> bool:
        """记入一次观测（θ 为未展开的极角）；返回是否被采纳。"""
        t = float(t)
        theta = float(theta)
        if not (math.isfinite(t) and math.isfinite(theta)):
            return False
        if self._last_t is not None:
            dt = t - self._last_t
            if dt <= 0.0:
                return False
            if dt > 1.0:          # 数据断档（暂停/丢帧）→ 重新开始
                self._samples.clear()
        if self._last_t is None:
            theta_u = theta
        else:
            # 按 72° 周期做相位展开：取与上一展开值最近的等价角
            k = round((self._last_theta - theta) / TARGET_STEP)
            theta_u = theta + k * TARGET_STEP
            dt = max(1e-3, t - self._last_t)
            if abs(theta_u - self._last_theta) / dt > self.max_rate * 2.5:
                # 跳变过大：视为目标切换/误检，保留但清空历史重来
                self._samples.clear()
                theta_u = theta
        self._samples.append((t, theta_u))
        self._last_t = t
        self._last_theta = theta_u
        return True

    @property
    def sample_count(self) -> int:
        return len(self._samples)

    # ------------------------------------------------------------------ 拟合
    def _window(self, now: float, seconds: float) -> tuple:
        t_arr = np.asarray([s[0] for s in self._samples], dtype=float)
        th_arr = np.asarray([s[1] for s in self._samples], dtype=float)
        if t_arr.size == 0:
            return np.empty(0), np.empty(0)
        mask = t_arr >= (now - seconds)
        return t_arr[mask], th_arr[mask]

    @staticmethod
    def _linear_fit(tau: np.ndarray, theta: np.ndarray) -> tuple:
        if tau.size < 3:
            return None
        mat = np.column_stack([np.ones_like(tau), tau])
        coef, *_ = np.linalg.lstsq(mat, theta, rcond=None)
        resid = theta - mat @ coef
        rmse = float(np.sqrt(np.mean(resid ** 2)))
        return coef[0], coef[1], rmse

    def _sine_fit(self, tau: np.ndarray, theta: np.ndarray) -> Optional[tuple]:
        if tau.size < 6:
            return None
        best = None
        omega = self.omega_min
        while omega <= self.omega_max + 1e-9:
            mat = np.column_stack(
                [np.ones_like(tau), tau, np.cos(omega * tau), np.sin(omega * tau)]
            )
            coef, *_ = np.linalg.lstsq(mat, theta, rcond=None)
            resid = theta - mat @ coef
            rmse = float(np.sqrt(np.mean(resid ** 2)))
            if best is None or rmse < best[0]:
                best = (rmse, omega, coef)
            omega += self.omega_step
        return best

    def predict(self, now: float, tau_pred: float = 0.0) -> PredictionResult:
        """在 ``now + tau_pred`` 时刻的预测极角（rad，展开值）。"""
        res = PredictionResult(samples=len(self._samples))
        if len(self._samples) < 3:
            return res
        now = float(now)
        t_lin, th_lin = self._window(now, self.window_linear)
        if t_lin.size < 3:
            return res
        # ---- 静态判定 ----
        t_st, th_st = self._window(now, self.window_static)
        if t_st.size >= 3 and float(np.max(th_st) - np.min(th_st)) < self.static_ptp:
            res.ok = True
            res.mode = "static"
            res.theta = float(th_st[-1])
            res.theta_now = float(th_st[-1])
            res.omega = 0.0
            res.residual = float(np.std(th_st))
            return res
        # ---- 线性（匀速）拟合 ----
        t_ref = now
        lin = self._linear_fit(t_lin - t_ref, th_lin)
        if lin is None:
            return res
        c0, c1, lin_rmse = lin
        mode = "constant"
        omega_est = c1
        theta_pred = c0 + c1 * tau_pred
        theta_now = c0
        res_rmse = lin_rmse
        # ---- 正弦拟合（大符）：仅当明显优于线性时采用 ----
        t_sin, th_sin = self._window(now, self.window_sine)
        if t_sin.size >= 8:
            sine = self._sine_fit(t_sin - t_ref, th_sin)
            if sine is not None:
                sin_rmse, sin_omega, sin_coef = sine
                if sin_rmse < self.sine_gain * lin_rmse and sin_rmse < 0.02:
                    mode = "sine"
                    c0, c1, a_c, b_c = sin_coef
                    # τ=0 时模型值为 c0 + a_c（cos(0)=1、sin(0)=0），不是 c0
                    theta_now = c0 + a_c
                    theta_pred = (
                        c0
                        + c1 * tau_pred
                        + a_c * math.cos(sin_omega * tau_pred)
                        + b_c * math.sin(sin_omega * tau_pred)
                    )
                    omega_est = c1 - a_c * sin_omega * math.sin(sin_omega * tau_pred) + b_c * sin_omega * math.cos(
                        sin_omega * tau_pred
                    )
                    res_rmse = sin_rmse
        elif lin_rmse >= self.linear_rmse:
            # 数据不足且线性不成立：先不预测
            return res
        if lin_rmse > self.linear_rmse and mode == "constant":
            # 线性残差过大但数据不足以做正弦拟合 → 只用最近点
            res.ok = True
            res.mode = "constant"
            res.theta = float(th_lin[-1]) + c1 * tau_pred
            res.theta_now = float(th_lin[-1])
            res.omega = c1
            res.residual = lin_rmse
            return res
        res.ok = True
        res.mode = mode
        res.theta = float(theta_pred)
        res.theta_now = float(theta_now)
        res.omega = float(omega_est)
        res.residual = float(res_rmse)
        return res

    def predict_theta(self, now: float, tau_pred: float = 0.0) -> float:
        """便捷接口：只取预测极角，失败时返回最近观测值。"""
        res = self.predict(now, tau_pred)
        if res.ok:
            return res.theta
        return self._last_theta
