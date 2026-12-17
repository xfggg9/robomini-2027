#!/usr/bin/env python3
"""离线/在线评测（M3.8）：对比视觉估计与仿真真值，统计命中率、超发与延迟。

注意：本脚本**只用于评估**，订阅仿真真值（/rune/state、/score），
不进入算法主链路。运行方式（仿真+视觉已在跑时）：

    source tools/ros_env.sh
    python3 tools/eval/eval_run.py --duration 60 --out evidence/eval_xxx

输出：JSON（机读）+ Markdown 表格（直接贴技术文档）。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time
from collections import Counter, deque

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from robomini_interfaces.msg import GimbalToVision, RuneState
from robomini_interfaces.msg import ScoreBoard
from robomini_vision_interfaces.msg import AimStatus, RuneDetection
from robomini_vision.common.geometry import default_geometry
from robomini_vision.solver.pose_solver import solve_target

#: /rune/state.stage -> 名称
STAGE_NAMES = {0: "fixed", 1: "random_fixed", 2: "small", 3: "big"}


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class EvalNode(Node):
    def __init__(self, side: str) -> None:
        # 与仿真时间对齐：/clock 的仿真时钟（否则真值/云台时间戳无法对齐）
        super().__init__(
            "eval_run",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.geom = default_geometry(side)
        self.det: RuneDetection | None = None
        self.gimbal = None
        self.rune = None
        self.score = None
        self.status = None
        # 评估窗口起点快照：/rune/reset 只清记分/灯态，不清发弹累计；
        # 若评测在复位后启动，必须减去这些初值，才能得到窗口内的真实增减量。
        self._initial_score = None
        self._initial_balls = None
        self._initial_penalty = 0
        self._initial_mode_hits = [0, 0, 0, 0]
        self._initial_shots = None
        self._initial_hits = None
        self.gimbal_hist = deque(maxlen=500)   # (stamp, yaw, pitch)
        self.rune_stamp = 0.0
        self.fire_errs = []                    # (err_yaw, err_pitch) at fire frames
        self.create_subscription(RuneDetection, "/vision/rune_detection", self._on_det, qos_profile_sensor_data)
        self.create_subscription(GimbalToVision, "/gimbal_to_vision", self._on_gimbal, qos_profile_sensor_data)
        self.create_subscription(RuneState, "/rune/state", self._on_rune, qos_profile_sensor_data)
        self.create_subscription(AimStatus, "/vision/aim_status", self._on_status, qos_profile_sensor_data)
        self.create_subscription(ScoreBoard, "/score", self._on_score, qos_profile_sensor_data)

        self.samples = 0
        self.pending_ok = 0
        self.theta_err = []
        self.active_match = 0
        self.err_yaw = []
        self.err_pitch = []
        self.stage_seq = []
        self.first_hit_time = {}
        self.t_start = time.time()
        self.mode_counter = Counter()
        self._last_sample = 0.0

    # ---------------------------------------------------------------- 回调
    def _on_det(self, msg: RuneDetection) -> None:
        self.det = msg

    def _on_gimbal(self, msg: GimbalToVision) -> None:
        self.gimbal = msg
        now = float(self.get_clock().now().nanoseconds) * 1e-9
        self.gimbal_hist.append((now, float(msg.yaw), float(msg.pitch)))

    def _on_rune(self, msg: RuneState) -> None:
        self.rune = msg
        self.rune_stamp = float(msg.stamp.sec) + float(msg.stamp.nanosec) * 1e-9
        name = STAGE_NAMES.get(int(msg.stage), str(msg.stage))
        if not self.stage_seq or self.stage_seq[-1] != name:
            self.stage_seq.append(name)

    def _on_status(self, msg: AimStatus) -> None:
        if self._initial_shots is None:
            self._initial_shots = int(msg.shots)
            self._initial_hits = int(msg.hits)
        prev_state = int(self.status.fire_state) if self.status is not None else -1
        self.status = msg
        self.mode_counter[str(msg.motion_mode)] += 1
        if int(msg.fire_state) == 2 and prev_state != 2:
            # 开火帧误差单独统计（稳态瞄准精度）
            self.fire_errs.append((float(msg.err_yaw), float(msg.err_pitch)))
        elif int(msg.fire_state) == 1:
            self.err_yaw.append(float(msg.err_yaw))
            self.err_pitch.append(float(msg.err_pitch))

    def _on_score(self, msg: ScoreBoard) -> None:
        if self._initial_score is None:
            self._initial_score = int(msg.total)
            self._initial_balls = int(msg.balls_fired)
            self._initial_penalty = int(msg.penalty)
            self._initial_mode_hits = [int(v) for v in msg.mode_hits]
        self.score = msg

    # ---------------------------------------------------------------- 采样
    def _gimbal_at(self, stamp: float):
        """取与检测帧时间戳最接近的云台角（避免用当前角反投影旧帧）。"""
        if not self.gimbal_hist:
            return None
        return min(self.gimbal_hist, key=lambda item: abs(item[0] - stamp))

    def sample(self) -> None:
        if self.det is None or self.gimbal is None or self.rune is None:
            return
        now = float(self.get_clock().now().nanoseconds) * 1e-9
        if now - self._last_sample < 0.05:      # 固定 20 Hz 采样
            return
        self._last_sample = now
        det = self.det
        det_stamp = float(det.header.stamp.sec) + float(det.header.stamp.nanosec) * 1e-9
        gim = self._gimbal_at(det_stamp)
        if gim is None:
            return
        # 时间对齐：真值与检测偏差过大时不计入角度统计
        aligned = abs(self.rune_stamp - det_stamp) <= 0.06
        self.samples += 1
        truth_states = list(self.rune.target_states)
        truth_active = sum(1 for s in truth_states if int(s) == 2)
        if int(det.active_count) == truth_active:
            self.active_match += 1
        if not det.pending_valid or 1 not in truth_states:
            return
        # 只统计稳定锁定帧（排除 SEARCH/COAST 过渡），否则换靶/旋转时会混入陈旧目标
        if float(det.confidence) < 0.5:
            return
        sol = solve_target(
            self.geom,
            float(det.pending_center[0]),
            float(det.pending_center[1]),
            float(gim[1]),
            float(gim[2]),
        )
        if not sol.valid or not aligned:
            return
        truth_theta = float(self.rune.target_angles[truth_states.index(1)])
        err = abs(_wrap(sol.theta - truth_theta))
        if err < 0.10:      # 10° 内视为锁定成功
            self.pending_ok += 1
        self.theta_err.append(err)

    # ---------------------------------------------------------------- 报告
    def report(self, duration: float) -> dict:
        def rms(vals):
            return math.sqrt(sum(v * v for v in vals) / len(vals)) if vals else 0.0

        data = {
            "duration_s": round(duration, 2),
            "samples": self.samples,
            "pending_lock_rate": round(self.pending_ok / self.samples, 4) if self.samples else 0.0,
            "theta_err_rms_deg": round(math.degrees(rms(self.theta_err)), 3),
            "theta_err_max_deg": round(math.degrees(max(self.theta_err)), 3) if self.theta_err else 0.0,
            "active_count_match_rate": round(self.active_match / self.samples, 4) if self.samples else 0.0,
            "aim_err_yaw_rms_deg": round(math.degrees(rms(self.err_yaw)), 3),
            "aim_err_pitch_rms_deg": round(math.degrees(rms(self.err_pitch)), 3),
            "fire_err_yaw_max_deg": round(math.degrees(max(abs(v[0]) for v in self.fire_errs)), 3) if self.fire_errs else 0.0,
            "fire_err_pitch_max_deg": round(math.degrees(max(abs(v[1]) for v in self.fire_errs)), 3) if self.fire_errs else 0.0,
            "fire_frames": len(self.fire_errs),
            "stages": self.stage_seq,
            "motion_modes": dict(self.mode_counter),
        }
        if self.score is not None:
            initial_score = int(self._initial_score or 0)
            initial_balls = int(self._initial_balls or 0)
            initial_penalty = int(self._initial_penalty or 0)
            data.update(
                {
                    "score_total": int(self.score.total) - initial_score,
                    "score_penalty": int(self.score.penalty) - initial_penalty,
                    "balls_fired": int(self.score.balls_fired) - initial_balls,
                    "mode_hits": [
                        int(v) - int(i)
                        for v, i in zip(self.score.mode_hits, self._initial_mode_hits)
                    ],
                }
            )
        if self.status is not None:
            data["fire_shots"] = int(self.status.shots) - int(self._initial_shots or 0)
            data["visual_hits"] = int(self.status.hits) - int(self._initial_hits or 0)
        return data

    @staticmethod
    def markdown(data: dict) -> str:
        lines = [
            "| 指标 | 值 |",
            "|---|---|",
            f"| 采样时长 | {data.get('duration_s', 0):.1f} s |",
            "| 计数口径 | 评估窗口内增量（已扣除启动/复位前累计值） |",
            f"| 采样帧数 | {data.get('samples', 0)} |",
            f"| pending 锁定率 | {data.get('pending_lock_rate', 0) * 100:.1f}% |",
            f"| 靶极角误差 RMS | {data.get('theta_err_rms_deg', 0):.2f}° |",
            f"| 靶极角误差 MAX | {data.get('theta_err_max_deg', 0):.2f}° |",
            f"| active 计数一致率 | {data.get('active_count_match_rate', 0) * 100:.1f}% |",
            f"| 云台 yaw 误差 RMS | {data.get('aim_err_yaw_rms_deg', 0):.2f}° |",
            f"| 云台 pitch 误差 RMS | {data.get('aim_err_pitch_rms_deg', 0):.2f}° |",
            f"| 开火帧 yaw/pitch 最大误差 | {data.get('fire_err_yaw_max_deg', 0):.2f}° / {data.get('fire_err_pitch_max_deg', 0):.2f}° |",
            f"| 阶段序列 | {' → '.join(data.get('stages', []))} |",
            f"| 运动模式分布 | {data.get('motion_modes', {})} |",
            f"| 总分 / 扣分 | {data.get('score_total', 'N/A')} / {data.get('score_penalty', 'N/A')} |",
            f"| 已发弹数 | {data.get('balls_fired', 'N/A')} |",
            f"| 各模式命中数 | {data.get('mode_hits', 'N/A')} |",
            f"| 视觉发弹 / 视觉命中 | {data.get('fire_shots', 'N/A')} / {data.get('visual_hits', 'N/A')} |",
        ]
        return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=60.0, help="采样时长 s")
    parser.add_argument("--side", default="blue")
    parser.add_argument("--out", default="", help="JSON 输出路径")
    args = parser.parse_args()

    rclpy.init()
    node = EvalNode(args.side)
    t0 = time.time()
    try:
        while time.time() - t0 < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.sample()
    except KeyboardInterrupt:
        pass
    data = node.report(time.time() - t0)
    md = node.markdown(data)
    print(md)
    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as handle:
            json.dump(data, handle, ensure_ascii=False, indent=2)
        with open(os.path.splitext(args.out)[0] + ".md", "w", encoding="utf-8") as handle:
            handle.write("# 评测报告\n\n" + md + "\n")
        print(f"\n[json] {args.out}")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
