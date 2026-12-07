#!/usr/bin/env python3
"""大能量机关参数边界组测试（中期考核 ④ 的补充验证）。

规则（`docs/10` `FLD-10`）：大符每轮速度 `spd(t) = a·sin(ωt) + b`，`b = 2.090 − a`，
`a ∈ [0.780, 1.045]`、`ω ∈ [1.884, 2.000]` 每轮随机。本脚本用 `/rune/set_mode`
把 a/ω 固定到取值范围的 4 个角点，逐组验证「拟合 → 预测 → 命中 5 靶」，输出 JSON/Markdown。

前置：仿真 + 视觉已在运行（`tools/run_demo.sh` 或 `tools/run_sim.sh` + `tools/run_algo.sh`）。
用法::

    python3 tools/big_boundary_test.py --out evidence/eval/big_boundary.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time

import rclpy
from rclpy.node import Node

from robomini_interfaces.msg import ScoreBoard
from robomini_interfaces.srv import SetRuneMode
from std_srvs.srv import Trigger

#: 规则边界 4 角点（a, ω）
CORNERS = [
    (0.780, 1.884, "min a / min ω"),
    (0.780, 2.000, "min a / max ω"),
    (1.045, 1.884, "max a / min ω"),
    (1.045, 2.000, "max a / max ω"),
]


class BoundaryTest(Node):
    def __init__(self) -> None:
        super().__init__("big_boundary_test")
        self.score: ScoreBoard | None = None
        self.create_subscription(ScoreBoard, "/score", self._on_score, 10)
        self.client = self.create_client(SetRuneMode, "/rune/set_mode")
        self.reset_client = self.create_client(Trigger, "/rune/reset")
        self.hits0 = 0
        self.balls0 = 0

    def _on_score(self, msg: ScoreBoard) -> None:
        self.score = msg

    def _now(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def wait(self, seconds: float) -> None:
        end = time.time() + seconds
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_for(self, cond, timeout: float) -> bool:
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            if cond():
                return True
        return False

    def reset_rune(self) -> str:
        """复位裁判状态机到 fixed（保证每组从“有 pending 的新一轮”开始）。

        不带复位直接连续 set_mode 时，上一轮 5 靶全部 active 且 auto_advance=false，
        裁判不会产生新的 pending，视觉侧正确地“看不到目标”，测试会把这种情况误记为
        算法失败。复位只影响裁判状态机，不动仿真世界。
        """
        if not self.reset_client.wait_for_service(timeout_sec=10.0):
            return "service /rune/reset 不可用"
        future = self.reset_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        res = future.result()
        return "ok" if (res is not None and res.success) else "reset 失败"

    def set_mode(self, a: float, omega: float) -> str:
        if not self.client.wait_for_service(timeout_sec=10.0):
            return "service /rune/set_mode 不可用"
        req = SetRuneMode.Request()
        req.mode = "big"
        req.a = float(a)
        req.omega = float(omega)
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        res = future.result()
        if res is None:
            return "服务调用超时"
        return f"{res.success} {res.message}"

    def big_hits(self) -> int:
        return int(self.score.mode_hits[3]) if self.score is not None else 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default="")
    parser.add_argument("--timeout", type=float, default=45.0, help="每组等待上限 s")
    parser.add_argument("--settle", type=float, default=1.0, help="切模式后等待 s")
    args = parser.parse_args()

    rclpy.init()
    node = BoundaryTest()
    if not node.wait_for(lambda: node.score is not None, 15.0):
        print("[FAIL] 15 s 内未收到 /score，确认仿真+视觉已启动")
        return 1
    print(f"[init] 当前 score={node.score.total} mode_hits={list(node.score.mode_hits)}")

    results = []
    for a, omega, label in CORNERS:
        print(f"\n===== 边界组 a={a:.3f} ω={omega:.3f}（{label}）=====")
        print(f"[reset] {node.reset_rune()}")
        node.wait(args.settle)
        # 基线必须在 set_mode *之前* 采：切换后算法可能在 1-2 s 内就打出首发，
        # 若在切换后再读取基线会把已发生的命中漏计（旧版本 G1 误判 4/5 的原因）。
        hits0 = node.big_hits()
        balls0 = int(node.score.balls_fired)
        msg = node.set_mode(a, omega)
        print(f"[set_mode] {msg}")
        t0 = node._now()
        ok = node.wait_for(lambda: node.big_hits() >= hits0 + 5, args.timeout)
        elapsed = node._now() - t0
        hits = node.big_hits() - hits0
        balls = int(node.score.balls_fired) - balls0
        row = {
            "a": a,
            "omega": omega,
            "label": label,
            "completed_5": bool(hits >= 5),
            "hits": hits,
            "shots": balls,
            "elapsed_s": round(elapsed, 2),
            "hit_rate": round(hits / max(1, balls), 3),
            "timeout": not ok,
        }
        results.append(row)
        print(f"[result] 5靶完成={ok} 命中={hits} 发弹={balls} 用时={elapsed:.1f}s 命中率={row['hit_rate']:.2%}")
        if not ok:
            print("[warn] 该组未在超时内完成 5 靶（可能是拟合窗口不足或预测失败）")

    summary = {
        "tests": results,
        "all_completed": all(r["completed_5"] for r in results),
        "total_shots": sum(r["shots"] for r in results),
        "total_hits": sum(r["hits"] for r in results),
    }
    print("\n| 组 | a | ω | 5 靶完成 | 命中 | 发弹 | 用时 s | 命中率 |")
    print("|---|---|---|---|---|---|---|---|")
    for r in results:
        print(f"| {r['label']} | {r['a']:.3f} | {r['omega']:.3f} | "
              f"{'是' if r['completed_5'] else '否'} | {r['hits']} | {r['shots']} | "
              f"{r['elapsed_s']:.1f} | {r['hit_rate']:.0%} |")
    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        print(f"\n[json] {args.out}")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
