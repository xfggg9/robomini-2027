"""火控与阶段（M3.7）：一靶一发、命中确认、零超发。

规则约束（R1 §5.5.1/§5.5.3/§7.3）：
* 每次只有唯一 pending 靶可打，重复命中已激活靶无效；
* 每超发 1 颗扣 20 分且命中无效 → 必须「确认命中再打下一靶」；
* 自主模式禁止人工持续操控 → 本状态机全自动推进。

命中确认使用**视觉可观测量**（不依赖仿真真值）：命中后本靶转为 active，
detector 输出的 ``active_count`` 会 +1。单发脉冲后等待该增量；
超时则重试（至多 max_retry 次），之后等待 pending 更新，绝不连喷。
"""

from __future__ import annotations

from dataclasses import dataclass

__all__ = ["IDLE", "TRACK", "FIRE", "COOLDOWN", "FireController", "FireEvent"]

IDLE = 0      # 无有效待激活靶
TRACK = 1     # 跟踪/预测中
FIRE = 2      # 已发弹，等待命中确认
COOLDOWN = 3  # 命中后短冷却，等待下一待激活靶稳定


@dataclass
class FireEvent:
    fired: bool = False
    hit: bool = False
    miss: bool = False
    state: int = IDLE


class FireController:
    def __init__(
        self,
        hit_timeout: float = 0.85,
        cooldown: float = 0.55,
        max_retry: int = 3,
    ) -> None:
        self.hit_timeout = float(hit_timeout)
        self.cooldown = float(cooldown)
        self.max_retry = int(max_retry)
        self.state = IDLE
        self.shots = 0
        self.hits = 0
        self.misses = 0
        self.last_hit_valid = False
        self._fire_time = 0.0
        self._cool_until = 0.0
        self._active_before = 0
        self._retries = 0
        self._fired_theta = 0.0
        self._last_event = FireEvent()

    # ------------------------------------------------------------------ 复位
    def reset(self) -> None:
        self.state = IDLE
        self._retries = 0
        self._fire_time = 0.0
        self._cool_until = 0.0

    # ------------------------------------------------------------------ 周期更新
    def update(self, now: float, pending_valid: bool, active_count: int) -> FireEvent:
        """每个控制周期调用一次；返回本周期发生的事件。"""
        event = FireEvent(state=self.state)
        now = float(now)
        active_count = int(active_count)

        if self.state == FIRE:
            if active_count > self._active_before:
                # 命中：本靶已转 active，等待冷却后重锁
                self.hits += 1
                self.last_hit_valid = True
                self.state = COOLDOWN
                self._cool_until = now + self.cooldown
                self._retries = 0
                event.hit = True
            elif now - self._fire_time > self.hit_timeout:
                self.last_hit_valid = False
                self.misses += 1
                self._retries += 1
                event.miss = True
                if self._retries > self.max_retry:
                    # 多次未确认：等待 pending 更新（换靶/阶段推进）后再跟踪
                    self.state = IDLE
                else:
                    self.state = TRACK
        elif self.state == COOLDOWN:
            if now >= self._cool_until:
                self.state = TRACK if pending_valid else IDLE
        elif self.state == TRACK:
            if not pending_valid:
                self.state = IDLE
        else:  # IDLE
            if pending_valid:
                self.state = TRACK
                self._retries = 0
        event.state = self.state
        self._last_event = event
        return event

    # ------------------------------------------------------------------ 开火
    def can_fire(self, now: float, aim_ok: bool, stable: bool, mode_ok: bool) -> bool:
        """只有跟踪中、已对准、目标稳定且预测模式可用时允许开火。"""
        return bool(
            self.state == TRACK
            and aim_ok
            and stable
            and mode_ok
            and now >= self._cool_until
        )

    def fire(self, now: float, active_count: int, theta: float = 0.0) -> bool:
        """记录一次单发脉冲（调用方负责下发 mode=2 一次）。"""
        if self.state != TRACK:
            return False
        self.shots += 1
        self._fire_time = float(now)
        self._active_before = int(active_count)
        self._fired_theta = float(theta)
        self.state = FIRE
        return True

    # ------------------------------------------------------------------ 统计
    @property
    def hit_rate(self) -> float:
        if self.shots == 0:
            return 0.0
        return self.hits / float(self.shots)

    def as_dict(self) -> dict:
        return {
            "state": self.state,
            "shots": self.shots,
            "hits": self.hits,
            "misses": self.misses,
            "hit_rate": self.hit_rate,
            "last_hit_valid": self.last_hit_valid,
        }
