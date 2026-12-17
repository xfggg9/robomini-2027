"""自瞄主节点（M3.3–M3.8 的运行时编排）。

数据流::

    /vision/rune_detection ─┐
    /gimbal_to_vision ──────┼─► 解算待激活靶 (solver) ─► 预测 (predictor) ─►
                            │      弹道 (ballistic) ─► 云台指令 (controller) ─►
                            └─► 火控状态机 (fire_control) ─► /vision_to_gimbal

设计要点：
* 主链路**不订阅任何仿真真值话题**（真值话题清单与静态检查见 docs/20 §6）；
  命中确认靠 detector 的 ``active_count`` 增量，纯视觉闭环，可直接移植实车。
* 指令以 50 Hz 持续发布：仿真侧 1 s 无指令会回 idle，且云台是位置+前馈语义。
* 单发脉冲：命中/超时确认前不会发第二颗；连续未确认超过 ``max_retry`` 后按
  ``pending_generation`` 锁定当前 pending 目标，直到换靶/阶段重置才解除。
"""

from __future__ import annotations

import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from robomini_interfaces.msg import GimbalToVision, VisionToGimbal
from robomini_vision_interfaces.msg import AimStatus, RuneDetection

from .ballistic.solver import solve_aim
from .common.geometry import VisionGeometry, default_geometry, wrap_pi
from .controller.gimbal_controller import GimbalController
from .fire_control.fire_controller import COOLDOWN, FireController
from .predictor.rune_predictor import TARGET_STEP, RunePredictor
from .solver.pose_solver import solve_target

#: 预测模式 -> 是否可开火（unknown 仅在静止目标时短暂出现）
_FIREABLE_MODES = ("static", "constant", "sine")


class AimerNode(Node):
    def __init__(self) -> None:
        super().__init__("aimer_node")

        # ---------------------------------------------------------- 参数
        self.declare_parameter("side", "blue")
        self.declare_parameter("detection_topic", "/vision/rune_detection")
        self.declare_parameter("gimbal_topic", "/gimbal_to_vision")
        self.declare_parameter("command_topic", "/vision_to_gimbal")
        self.declare_parameter("status_topic", "/vision/aim_status")
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("latency", 0.06)
        self.declare_parameter("aim_tolerance", 0.006)
        self.declare_parameter("fire_cooldown", 0.55)
        self.declare_parameter("hit_timeout", 0.85)
        self.declare_parameter("max_retry", 3)
        self.declare_parameter("pred_window_linear", 1.0)
        self.declare_parameter("pred_window_sine", 2.4)
        self.declare_parameter("pred_static_ptp", 0.05)
        self.declare_parameter("pred_linear_rmse", 0.012)
        self.declare_parameter("pred_omega_min", 1.80)
        self.declare_parameter("pred_omega_max", 2.10)
        self.declare_parameter("pred_omega_step", 0.005)
        self.declare_parameter("enable_fire", True)
        self.declare_parameter("bullet_speed", 12.0)
        self.declare_parameter("min_confidence", 0.35)
        self.declare_parameter("detection_timeout", 0.35)

        side = str(self.get_parameter("side").value)
        self.geom: VisionGeometry = default_geometry(side)
        self.bullet_speed = float(self.get_parameter("bullet_speed").value)
        self.control_rate = max(5.0, float(self.get_parameter("control_rate").value))
        self.latency = max(0.0, float(self.get_parameter("latency").value))
        self.aim_tolerance = max(1e-4, float(self.get_parameter("aim_tolerance").value))
        self.enable_fire = bool(self.get_parameter("enable_fire").value)
        self.min_confidence = float(self.get_parameter("min_confidence").value)
        self.detection_timeout = max(0.05, float(self.get_parameter("detection_timeout").value))

        self.predictor = RunePredictor(
            window_linear=float(self.get_parameter("pred_window_linear").value),
            window_sine=float(self.get_parameter("pred_window_sine").value),
            static_ptp=float(self.get_parameter("pred_static_ptp").value),
            linear_rmse=float(self.get_parameter("pred_linear_rmse").value),
            omega_min=float(self.get_parameter("pred_omega_min").value),
            omega_max=float(self.get_parameter("pred_omega_max").value),
            omega_step=float(self.get_parameter("pred_omega_step").value),
        )
        self.controller = GimbalController(self.geom)
        self.fire = FireController(
            hit_timeout=float(self.get_parameter("hit_timeout").value),
            cooldown=float(self.get_parameter("fire_cooldown").value),
            max_retry=int(self.get_parameter("max_retry").value),
        )

        # ---------------------------------------------------------- 状态
        self.det: RuneDetection | None = None
        self.det_stamp = 0.0
        self.gimbal_yaw = 0.0
        self.gimbal_pitch = 0.0
        self.gimbal_stamp = 0.0
        self.have_gimbal = False
        self.gimbal_hist = deque(maxlen=200)   # (stamp, yaw, pitch)

        self._last_cmd = None
        self._last_valid_det = -1e9
        self._search_logged = 0.0
        self._stable_count = 0
        self._stable_theta = None
        self._last_det_theta_t = None
        self._pred_omega_last = 0.0
        self._last_status = 0.0
        self._last_loop_time = time.time()
        self._loop_dt = 0.02
        self._latency_ms = 0.0

        # ---------------------------------------------------------- 通信
        self.pub_cmd = self.create_publisher(VisionToGimbal, str(self.get_parameter("command_topic").value), 10)
        self.pub_status = self.create_publisher(AimStatus, str(self.get_parameter("status_topic").value), 10)
        self.create_subscription(
            RuneDetection,
            str(self.get_parameter("detection_topic").value),
            self._on_detection,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            GimbalToVision,
            str(self.get_parameter("gimbal_topic").value),
            self._on_gimbal,
            qos_profile_sensor_data,
        )
        self.create_timer(1.0 / self.control_rate, self._on_timer)

        self.get_logger().info(
            f"aimer_node 启动: side={side} 控制频率={self.control_rate:.0f}Hz "
            f"开火={self.enable_fire} 弹速={self.bullet_speed:.1f}m/s 延迟补偿={self.latency*1000:.0f}ms"
        )

    # ------------------------------------------------------------------ 回调
    def _now(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _on_gimbal(self, msg: GimbalToVision) -> None:
        self.gimbal_yaw = float(msg.yaw)
        self.gimbal_pitch = float(msg.pitch)
        self.gimbal_stamp = self._now()
        self.gimbal_hist.append((self.gimbal_stamp, self.gimbal_yaw, self.gimbal_pitch))
        self.have_gimbal = True

    def _gimbal_at(self, stamp: float) -> tuple:
        """取与图像时间戳最接近的云台角（图像曝光时刻的相机位姿）。"""
        if not self.gimbal_hist:
            return self.gimbal_yaw, self.gimbal_pitch
        best = min(self.gimbal_hist, key=lambda item: abs(item[0] - stamp))
        return float(best[1]), float(best[2])

    def _on_detection(self, msg: RuneDetection) -> None:
        self.det = msg
        self.det_stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if self.det_stamp <= 0.0:
            self.det_stamp = self._now()
        # 用当前云台角把 pending 像素解算成极角，喂给预测器
        if msg.pending_valid:
            yaw_img, pitch_img = self._gimbal_at(self.det_stamp)
            sol = solve_target(
                self.geom,
                float(msg.pending_center[0]),
                float(msg.pending_center[1]),
                yaw_img,
                pitch_img,
                bullet_speed=self.bullet_speed,
            )
            if sol.valid:
                self._last_valid_det = self.det_stamp
                self.predictor.update(self.det_stamp, sol.theta)
                dt = 0.05 if self._last_det_theta_t is None else max(0.01, self.det_stamp - self._last_det_theta_t)
                self._last_det_theta_t = self.det_stamp
                # 旋转靶相邻帧极角变化 = 角速度 × dt；稳定判据需扣除预期运动量，
                # 否则大符/小符高速段会永远判为"不稳定"而无法开火（G4 角点死锁的根因）。
                tolerance = 0.06 + 1.8 * abs(float(self._pred_omega_last)) * dt
                if self._stable_theta is None or abs(wrap_pi(sol.theta - self._stable_theta)) < tolerance:
                    self._stable_count += 1
                else:
                    self._stable_count = 1
                self._stable_theta = sol.theta
                self._latency_ms = max(
                    0.0, (self._now() - self.det_stamp) * 1000.0
                )
            else:
                self._stable_count = 0
                self._stable_theta = None
        else:
            self._stable_count = 0
            self._stable_theta = None

    # ------------------------------------------------------------------ 主循环
    def _on_timer(self) -> None:
        now = self._now()
        loop_time = time.time()
        self._loop_dt = min(0.2, max(1e-3, loop_time - self._last_loop_time))
        self._last_loop_time = loop_time

        if not self.have_gimbal:
            return

        det = self.det
        det_fresh = (
            det is not None
            and det.pending_valid
            and (now - self.det_stamp) <= self.detection_timeout
            and float(det.confidence) >= self.min_confidence
        )

        # ---------- 无有效目标：指向机关中心重新捕获（不读真值，仅用场地几何） ----------
        if not det_fresh:
            if now - self._last_valid_det > 0.4:
                self._publish_search(now)
            else:
                self._publish_hold(now)
            if det is None:
                self.fire.update(now, False, 0)
            else:
                # 无有效检测时不要把状态机当成“新目标/阶段重置”：沿用最近一帧的代次
                # 与 active_count（仍可用于确认上一发命中），但 pending_valid=False。
                self.fire.update(now, False, int(det.active_count), int(det.pending_generation))
            return

        # ---------- 解算待激活靶 ----------
        event = self.fire.update(
            now, bool(det.pending_valid), int(det.active_count), int(det.pending_generation)
        )
        if event.state == COOLDOWN:
            self._publish_search(now)
            if now - self._last_status >= 0.1:
                self._last_status = now
                self._publish_status(now, det, None, None, None, 0.0, 0.0, event)
            return

        yaw_img, pitch_img = self._gimbal_at(self.det_stamp)
        sol = solve_target(
            self.geom,
            float(det.pending_center[0]),
            float(det.pending_center[1]),
            yaw_img,
            pitch_img,
            bullet_speed=self.bullet_speed,
        )
        if not sol.valid:
            self._publish_hold(now)
            self.fire.update(now, False, int(det.active_count), int(det.pending_generation))
            return

        # ---------- 预测（含飞行时间/延迟补偿） ----------
        # 静止模式（固定靶/随机固定靶）不需要预测：换靶是"位置跳变"而非刚体转动，
        # 直接用当前实测极角；只有旋转模式才用模型外推，并把展开角映射回当前物理槽位。
        tau_pred = self.latency + sol.flight_time
        pred = self.predictor.predict(self.det_stamp, tau_pred)
        self._pred_omega_last = float(pred.omega) if pred.ok else 0.0
        mode_ok = pred.mode in _FIREABLE_MODES
        if pred.ok and pred.mode in ("constant", "sine"):
            n_slot = round((sol.theta - pred.theta_now) / TARGET_STEP)
            theta_use = pred.theta + n_slot * TARGET_STEP
        else:
            theta_use = sol.theta
            tau_pred = 0.0

        target_point = self.geom.target_center(theta_use)
        aim = solve_aim(self.geom, target_point, bullet_speed=self.bullet_speed)

        # ---------- 前馈：目标角速度 → 云台角速度 ----------
        ff_yaw = 0.0
        ff_pitch = 0.0
        if pred.ok and abs(pred.omega) > 1e-3:
            dtheta = float(pred.omega) * 0.05
            yaw_a = self.geom.yaw_pitch_to_point(target_point, self.gimbal_yaw, self.gimbal_pitch)[0]
            point_b = self.geom.target_center(theta_use + dtheta)
            yaw_b = self.geom.yaw_pitch_to_point(point_b, self.gimbal_yaw, self.gimbal_pitch)[0]
            ff_yaw = wrap_pi(yaw_b - yaw_a) / 0.05
            pitch_a = self.geom.yaw_pitch_to_point(target_point, self.gimbal_yaw, self.gimbal_pitch)[1]
            pitch_b = self.geom.yaw_pitch_to_point(point_b, self.gimbal_yaw, self.gimbal_pitch)[1]
            ff_pitch = (pitch_b - pitch_a) / 0.05

        cmd = self.controller.make_command(aim.yaw, aim.pitch, ff_yaw=ff_yaw, ff_pitch=ff_pitch)
        aligned, err_yaw, err_pitch = self.controller.aligned(
            cmd.yaw, cmd.pitch, self.gimbal_yaw, self.gimbal_pitch, self.aim_tolerance
        )

        # ---------- 火控 ----------
        stable = self._stable_count >= 3
        can_fire = (
            self.enable_fire
            and self.fire.can_fire(now, aligned, stable, mode_ok)
            and not aim.clamped
            and math.isfinite(cmd.yaw)
            and math.isfinite(cmd.pitch)
        )
        out = VisionToGimbal()
        out.yaw = float(cmd.yaw)
        out.pitch = float(cmd.pitch)
        out.yaw_vel = float(cmd.yaw_vel)
        out.pitch_vel = float(cmd.pitch_vel)
        out.yaw_acc = 0.0
        out.pitch_acc = 0.0
        if can_fire:
            self.fire.fire(now, int(det.active_count), theta=sol.theta)
            out.mode = 2                       # 单发脉冲：本帧 mode=2，下一帧自动回 1
            self.get_logger().info(
                f"开火 #{self.fire.shots}: yaw={math.degrees(cmd.yaw):.2f}° "
                f"pitch={math.degrees(cmd.pitch):.2f}° mode={pred.mode} "
                f"err=({math.degrees(err_yaw):.2f}°, {math.degrees(err_pitch):.2f}°)"
            )
        else:
            out.mode = 1
        self.pub_cmd.publish(out)
        self._last_cmd = out

        # ---------- 状态发布（10 Hz） ----------
        if now - self._last_status >= 0.1:
            self._last_status = now
            self._publish_status(now, det, sol, pred, cmd, err_yaw, err_pitch, event)

    # ------------------------------------------------------------------ 辅助
    def _publish_search(self, now: float) -> None:
        """丢失目标时把相机指向机关轴心：五靶相对轴心 ±10.3°，全靶进入视场后可重新捕获。

        使用场地几何（FLD-04/05、SIM-06），不依赖任何仿真真值话题。
        """
        center = self.geom.target_center(0.0)
        center = 0.5 * (center + self.geom.target_center(3.141592653589793))  # 轴心
        aim = solve_aim(self.geom, center, bullet_speed=self.bullet_speed)
        cmd = self.controller.make_command(aim.yaw, aim.pitch)
        out = VisionToGimbal()
        out.mode = 1
        out.yaw = float(cmd.yaw)
        out.pitch = float(cmd.pitch)
        out.yaw_vel = 0.0
        out.pitch_vel = 0.0
        self.pub_cmd.publish(out)
        if now - self._search_logged > 2.0:
            self._search_logged = now
            self.get_logger().info(
                f"目标丢失，指向机关中心重新捕获: yaw={math.degrees(cmd.yaw):.1f}° "
                f"pitch={math.degrees(cmd.pitch):.1f}°"
            )

    def _publish_hold(self, now: float) -> None:
        """无目标时保持当前位置（mode=1 心跳），避免仿真侧 1 s 超时回 idle。"""
        out = VisionToGimbal()
        out.mode = 1
        out.yaw = self.geom.clamp_yaw(self.gimbal_yaw)
        out.pitch = self.geom.clamp_pitch(self.gimbal_pitch)
        self.pub_cmd.publish(out)

    def _publish_status(self, now, det, sol, pred, cmd, err_yaw, err_pitch, event) -> None:
        msg = AimStatus()
        msg.header.stamp.sec = int(self.det_stamp)
        msg.header.stamp.nanosec = int((self.det_stamp % 1.0) * 1e9)
        msg.fire_state = int(self.fire.state)
        msg.motion_mode = str(pred.mode) if pred is not None else "unknown"
        if sol is not None and sol.point is not None:
            point = sol.point
        else:
            point = self.geom.target_center(0.0)
        msg.target_position = [float(point[0]), float(point[1]), float(point[2])]
        msg.target_yaw = float(cmd.yaw) if cmd is not None else float(self.gimbal_yaw)
        msg.target_pitch = float(cmd.pitch) if cmd is not None else float(self.gimbal_pitch)
        msg.gimbal_yaw = float(self.gimbal_yaw)
        msg.gimbal_pitch = float(self.gimbal_pitch)
        msg.err_yaw = float(err_yaw)
        msg.err_pitch = float(err_pitch)
        msg.distance = float(sol.distance) if sol is not None else 0.0
        msg.flight_time = float(sol.flight_time) if sol is not None else 0.0
        msg.hits = int(self.fire.hits)
        msg.shots = int(self.fire.shots)
        msg.last_hit_valid = bool(self.fire.last_hit_valid)
        msg.latency_ms = float(self._latency_ms)
        self.pub_status.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = AimerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
