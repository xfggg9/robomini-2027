"""灯效识别节点（M3.2 / 中期考核第 ① 题）。

输入：``/camera/image_raw``（rgb8 1280×720） + ``/gimbal_to_vision``（云台绝对角）。
输出：

* ``/vision/rune_detection``（``robomini_vision_interfaces/RuneDetection``）：
  5 靶灯态、pending 有效性/槽位/像素中心、5 个槽位像素中心与极角、已激活靶数、置信度；
* ``/vision/annotated``（``sensor_msgs/Image``，bgr8）：5 个靶 ROI 框 + 状态文字
  （PENDING 高亮红框 / ACTIVE 绿 / OFF 灰）+ pending 中心十字 + 左上角图例 / FPS / 模式，
  即中期考核第 ① 题的标注证据；
* 可选 ``annotated_dir``：按 ``annotated_save_rate`` 落盘 PNG（给演示视频剪辑用）。

约束：单帧处理 <15 ms；只处理最新帧（QoS depth=1 + best_effort），不订阅任何仿真真值话题。
"""

from __future__ import annotations

import math
import os
import time
from collections import deque
from typing import Deque, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from robomini_interfaces.msg import GimbalToVision
from robomini_vision_interfaces.msg import RuneDetection

from ..camera.camera_node import image_to_bgr, sim_time_of
from ..common.geometry import default_geometry
from .detection import (
    MODE_COAST,
    MODE_LOST,
    MODE_PENDING,
    MODE_SEARCH,
    TARGET_ACTIVE,
    TARGET_COUNT,
    TARGET_OFF,
    TARGET_PENDING,
    DetectionTracker,
    DetectorParams,
    FrameDetection,
    RuneDetector,
    TrackedDetection,
)

__all__ = ["DetectorNode", "main"]

_NAN = float("nan")

#: 标注配色（BGR）
_COLOR_PENDING = (0, 0, 255)     # 高亮红框
_COLOR_ACTIVE = (0, 220, 0)      # 绿
_COLOR_OFF = (150, 150, 150)     # 灰
_COLOR_BAR = (255, 255, 0)       # 青：灯条中心
_COLOR_CROSS = (0, 255, 255)     # 黄：pending 中心十字
_COLOR_HUD = (255, 255, 255)

_STATE_NAME = {TARGET_OFF: "OFF", TARGET_PENDING: "PENDING", TARGET_ACTIVE: "ACTIVE"}
_STATE_SHORT = {TARGET_OFF: "O", TARGET_PENDING: "P", TARGET_ACTIVE: "A"}
_MODE_COLOR = {
    MODE_PENDING: (0, 0, 255),
    MODE_COAST: (0, 165, 255),
    MODE_SEARCH: (0, 255, 255),
    MODE_LOST: (120, 120, 120),
}


def _as_int_list(value, length: int) -> List[int]:
    out = [int(v) for v in list(value)]
    if len(out) != length:
        raise ValueError(f"期望 {length} 个元素，收到 {value!r}")
    return out


class DetectorNode(Node):
    """图像 + 云台角 → 五靶状态 + 标注图。"""

    def __init__(self) -> None:
        super().__init__("detector_node")

        # ---------------------------------------------------------------- 参数
        self.declare_parameter("side", "blue")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("gimbal_topic", "/gimbal_to_vision")
        self.declare_parameter("detection_topic", "/vision/rune_detection")
        self.declare_parameter("annotated_topic", "/vision/annotated")
        self.declare_parameter("max_rate", 30.0)
        self.declare_parameter("detect_scale", 1.0)
        self.declare_parameter("hsv_lower_blue", [95, 170, 170])
        self.declare_parameter("hsv_upper_blue", [112, 255, 255])
        self.declare_parameter("hsv_lower_red", [0, 170, 170])
        self.declare_parameter("hsv_upper_red", [10, 255, 255])
        self.declare_parameter("hsv_lower_red2", [170, 170, 170])
        self.declare_parameter("hsv_upper_red2", [180, 255, 255])
        self.declare_parameter("bar_area_min", 25)
        self.declare_parameter("bar_area_max", 20000)
        self.declare_parameter("bar_min_side", 2.5)
        self.declare_parameter("bar_max_side", 120.0)
        self.declare_parameter("bar_max_aspect", 8.0)
        self.declare_parameter("morph_kernel", 3)
        self.declare_parameter("cluster_distance", 100.0)
        self.declare_parameter("pending_min_bars", 3)
        self.declare_parameter("active_min_bars", 2)
        self.declare_parameter("slot_lit_ratio_pending", 0.070)
        self.declare_parameter("slot_lit_ratio_active", 0.022)
        self.declare_parameter("roi_radius_scale", 1.0)
        self.declare_parameter("target_radius_tolerance", 0.10)
        self.declare_parameter("debounce_frames", 3)
        self.declare_parameter("max_lost_frames", 15)
        self.declare_parameter("state_debounce_frames", 3)
        self.declare_parameter("coast_confidence_decay", 0.55)
        self.declare_parameter("gimbal_timeout", 0.5)
        self.declare_parameter("image_compressed", False)  # true=订阅 /camera/image_raw/compressed（现实路径，低带宽）
        self.declare_parameter("gimbal_source", "topic")  # topic=仿真/实车云台反馈；fixed=现实相机演示（无云台）
        self.declare_parameter("fixed_yaw", 0.0)
        self.declare_parameter("fixed_pitch", 0.0)
        self.declare_parameter("annotated_dir", "")
        self.declare_parameter("annotated_save_rate", 5.0)
        self.declare_parameter("draw_bars", True)
        self.declare_parameter("annotate_mode", "full")  # full=调试全量标注；lights=仅保留灯效标注（交付视频用）
        self.declare_parameter("display", False)  # 现实路径直接在检测节点窗口显示标注图
        self.declare_parameter("window_name", "ROBOMINI annotated")
        self.declare_parameter("stats_period", 1.0)

        self.side = str(self.get_parameter("side").value)
        if self.side not in ("blue", "red"):
            raise RuntimeError(f"参数 side 必须是 blue/red，收到 {self.side!r}")
        self.gimbal_timeout = max(0.05, float(self.get_parameter("gimbal_timeout").value))
        self.image_compressed = bool(self.get_parameter("image_compressed").value)
        self.gimbal_source = str(self.get_parameter("gimbal_source").value).strip().lower()
        if self.gimbal_source not in ("topic", "fixed"):
            raise RuntimeError(f"参数 gimbal_source 必须是 topic/fixed，收到 {self.gimbal_source!r}")
        self.fixed_yaw = float(self.get_parameter("fixed_yaw").value)
        self.fixed_pitch = float(self.get_parameter("fixed_pitch").value)
        self.max_rate = max(0.0, float(self.get_parameter("max_rate").value))
        self.annotated_save_rate = max(0.0, float(self.get_parameter("annotated_save_rate").value))
        self.draw_bars = bool(self.get_parameter("draw_bars").value)
        self.annotate_mode = str(self.get_parameter("annotate_mode").value).strip().lower()
        if self.annotate_mode not in ("full", "lights"):
            self.annotate_mode = "full"
        self.annotated_dir = str(self.get_parameter("annotated_dir").value).strip()
        self.display_requested = bool(self.get_parameter("display").value)
        self.window_name = str(self.get_parameter("window_name").value)
        self.stats_period = max(0.2, float(self.get_parameter("stats_period").value))
        self._display_ok = False
        if self.display_requested:
            self._init_display()

        self.params = self._build_params()
        self.geometry = default_geometry(self.side)
        self.detector = RuneDetector(self.params, self.geometry)
        self.tracker = DetectionTracker(self.detector)

        # ---------------------------------------------------------------- 状态
        self._gimbal_hist: Deque[Tuple[float, float, float]] = deque(maxlen=200)
        self._last_proc_sim = -1e9
        self._frame_count = 0
        self._stat_frames = 0
        self._stat_pending = 0
        self._stat_start_sim: Optional[float] = None
        self._proc_ms_sum = 0.0
        self._proc_ms_max = 0.0
        self._lat_sum = 0.0
        self._lat_n = 0
        self._save_last_sim = -1e9
        self._save_count = 0
        self._save_dir_ready = False
        self._last_image_stamp = 0.0
        self._stat_last_sim: Optional[float] = None

        # ---------------------------------------------------------------- 通信
        sensor_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        if self.image_compressed:
            self.create_subscription(CompressedImage, str(self.get_parameter("image_topic").value),
                                     self._on_compressed, sensor_qos)
        else:
            self.create_subscription(Image, str(self.get_parameter("image_topic").value),
                                     self._on_image, sensor_qos)
        self.create_subscription(GimbalToVision, str(self.get_parameter("gimbal_topic").value),
                                 self._on_gimbal, 50)
        self.pub_detection = self.create_publisher(
            RuneDetection, str(self.get_parameter("detection_topic").value), 10)
        self.pub_annotated = self.create_publisher(
            Image, str(self.get_parameter("annotated_topic").value), sensor_qos)

        self.create_timer(self.stats_period, self._on_stats)

        self.get_logger().info(
            f"detector_node 启动: side={self.side} image={self.get_parameter('image_topic').value} "
            f"gimbal={self.get_parameter('gimbal_topic').value} gimbal_source={self.gimbal_source} "
            f"max_rate={self.max_rate:.0f}Hz "
            f"detect_scale={self.params.detect_scale:.2f} annotate_mode={self.annotate_mode} "
            f"annotated={(self.annotated_dir or 'off')} "
            f"pending_ratio={self.params.slot_lit_ratio_pending:.3f} "
            f"active_ratio={self.params.slot_lit_ratio_active:.3f}"
        )

    # ------------------------------------------------------------------ 参数
    def _build_params(self) -> DetectorParams:
        g = self.get_parameter
        return DetectorParams(
            side=self.side,
            hsv_lower_blue=tuple(_as_int_list(g("hsv_lower_blue").value, 3)),
            hsv_upper_blue=tuple(_as_int_list(g("hsv_upper_blue").value, 3)),
            hsv_lower_red=tuple(_as_int_list(g("hsv_lower_red").value, 3)),
            hsv_upper_red=tuple(_as_int_list(g("hsv_upper_red").value, 3)),
            hsv_lower_red2=tuple(_as_int_list(g("hsv_lower_red2").value, 3)),
            hsv_upper_red2=tuple(_as_int_list(g("hsv_upper_red2").value, 3)),
            bar_area_min=int(g("bar_area_min").value),
            bar_area_max=int(g("bar_area_max").value),
            bar_min_side=float(g("bar_min_side").value),
            bar_max_side=float(g("bar_max_side").value),
            bar_max_aspect=float(g("bar_max_aspect").value),
            morph_kernel=int(g("morph_kernel").value),
            cluster_distance=float(g("cluster_distance").value),
            pending_min_bars=int(g("pending_min_bars").value),
            active_min_bars=int(g("active_min_bars").value),
            slot_lit_ratio_pending=float(g("slot_lit_ratio_pending").value),
            slot_lit_ratio_active=float(g("slot_lit_ratio_active").value),
            roi_radius_scale=float(g("roi_radius_scale").value),
            target_radius_tolerance=float(g("target_radius_tolerance").value),
            detect_scale=float(g("detect_scale").value),
            debounce_frames=int(g("debounce_frames").value),
            max_lost_frames=int(g("max_lost_frames").value),
            state_debounce_frames=int(g("state_debounce_frames").value),
            coast_confidence_decay=float(g("coast_confidence_decay").value),
        )

    # ------------------------------------------------------------------ 工具
    def _sim_now(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _on_gimbal(self, msg: GimbalToVision) -> None:
        yaw, pitch = float(msg.yaw), float(msg.pitch)
        if not (math.isfinite(yaw) and math.isfinite(pitch)):
            return
        self._gimbal_hist.append((self._sim_now(), yaw, pitch))

    def _gimbal_at(self, stamp: float) -> Optional[Tuple[float, float]]:
        """取图像曝光时刻的云台角（在 100 Hz 反馈里就近取值 / 线性插值）。

        ``gimbal_source=fixed``：现实相机路径没有云台反馈，使用配置固定角，
        仅为让检测算法在真实图像上运行；不参与云台/发射控制。
        """
        if self.gimbal_source == "fixed":
            return float(self.fixed_yaw), float(self.fixed_pitch)
        if not self._gimbal_hist:
            return None
        if stamp <= 0.0:
            _, yaw, pitch = self._gimbal_hist[-1]
            return float(yaw), float(pitch)
        samples = self._gimbal_hist
        prev = None
        for sample in samples:
            if sample[0] >= stamp:
                if prev is None:
                    return float(sample[1]), float(sample[2])
                t0, y0, p0 = prev
                t1, y1, p1 = sample
                if t1 <= t0:
                    return float(y1), float(p1)
                a = max(0.0, min(1.0, (stamp - t0) / (t1 - t0)))
                return float(y0 + a * (y1 - y0)), float(p0 + a * (p1 - p0))
            prev = sample
        t0, y0, p0 = samples[-1]
        if abs(stamp - t0) <= max(0.5, self.gimbal_timeout):
            return float(y0), float(p0)
        return None

    # ------------------------------------------------------------------ 图像回调
    def _on_image(self, msg: Image) -> None:
        if not self._throttle():
            return
        stamp = sim_time_of(msg)
        self._last_image_stamp = stamp
        self._frame_count += 1
        try:
            bgr = image_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().warning(f"图像编码处理失败，跳过: {exc}", throttle_duration_sec=2.0)
            return
        self._process_bgr(bgr, msg.header, stamp)

    def _on_compressed(self, msg: CompressedImage) -> None:
        if not self._throttle():
            return
        stamp = sim_time_of(msg)
        self._last_image_stamp = stamp
        self._frame_count += 1
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if bgr is None:
            self.get_logger().warning("JPEG 解码失败，跳过", throttle_duration_sec=2.0)
            return
        self._process_bgr(bgr, msg.header, stamp)

    def _throttle(self) -> bool:
        now = self._sim_now()
        if self.max_rate > 0.0 and (now - self._last_proc_sim) < (1.0 / self.max_rate):
            return False
        self._last_proc_sim = now
        return True

    def _process_bgr(self, bgr: np.ndarray, header, stamp: float) -> None:
        now = self._sim_now()
        gimbal = self._gimbal_at(stamp)
        if gimbal is None:
            self.get_logger().warning("无云台反馈且 gimbal_source=topic，跳过", throttle_duration_sec=2.0)
            return

        t0 = time.perf_counter()
        yaw, pitch = gimbal
        frame = self.detector.detect(bgr, yaw, pitch, phase_hint=self.tracker.phase)
        tracked = self.tracker.update(frame)
        process_ms = (time.perf_counter() - t0) * 1e3

        latency = max(0.0, now - stamp) if stamp > 0.0 else 0.0
        if 0.0 <= latency < 10.0:
            self._lat_sum += latency
            self._lat_n += 1
        self._proc_ms_sum += process_ms
        self._proc_ms_max = max(self._proc_ms_max, process_ms)
        if tracked.pending_valid:
            self._stat_pending += 1
        self._stat_frames += 1

        self._publish_detection(tracked, header, stamp)
        annotated = self._annotate(bgr, tracked, frame, yaw, pitch, process_ms, latency)
        self._publish_annotated(annotated, header, stamp)
        if self.display_requested and self._display_ok:
            self._show(annotated)
        self._maybe_save(annotated, stamp, tracked)

    # ------------------------------------------------------------------ 显示
    def _init_display(self) -> None:
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            self.get_logger().warning("display:=true 但 DISPLAY 未设置，检测标注窗口不打开")
            return
        try:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            cv2.resizeWindow(self.window_name, 960, 540)
            self._display_ok = True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"无法创建检测标注窗口: {exc}")

    def _show(self, bgr: np.ndarray) -> None:
        try:
            cv2.imshow(self.window_name, bgr)
            cv2.waitKey(1)
        except Exception as exc:  # noqa: BLE001
            self._display_ok = False
            self.get_logger().warning(f"检测标注显示失败，已关闭窗口: {exc}")

    # ------------------------------------------------------------------ 发布
    def _publish_detection(self, tracked: TrackedDetection, header, stamp: float) -> None:
        msg = RuneDetection()
        msg.header.stamp = header.stamp
        msg.header.frame_id = header.frame_id or "camera"
        msg.states = [int(s) for s in tracked.states]
        msg.pending_valid = bool(tracked.pending_valid)
        msg.pending_index = int(tracked.pending_index)
        msg.pending_center = [float(tracked.pending_center[0]), float(tracked.pending_center[1])]
        msg.slot_centers = [float(x) for x in tracked.slot_centers]
        msg.theta = [float(x) for x in tracked.thetas]
        msg.active_count = int(tracked.active_count)
        msg.confidence = float(max(0.0, min(1.0, tracked.confidence)))
        msg.pending_generation = int(tracked.pending_generation)
        self.pub_detection.publish(msg)

    def _publish_empty(self, msg: Image, stamp: float) -> None:
        """无云台反馈时输出空检测（保持接口连续，不误报 pending）。"""
        det = RuneDetection()
        det.header.stamp = msg.header.stamp
        det.header.frame_id = msg.header.frame_id or "camera"
        det.states = [TARGET_OFF] * TARGET_COUNT
        det.pending_valid = False
        det.pending_index = 255
        det.pending_center = [_NAN, _NAN]
        det.slot_centers = [_NAN] * (2 * TARGET_COUNT)
        det.theta = [_NAN] * TARGET_COUNT
        det.active_count = 0
        det.confidence = 0.0
        det.pending_generation = 0
        self.pub_detection.publish(det)
        try:
            bgr = image_to_bgr(msg)
        except ValueError:
            return
        cv2.putText(bgr, "NO GIMBAL FEEDBACK", (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 255), 3)
        self._publish_annotated(bgr, msg, stamp)

    def _publish_annotated(self, bgr: np.ndarray, header, stamp: float) -> None:
        msg = Image()
        msg.header = header
        msg.height = int(bgr.shape[0])
        msg.width = int(bgr.shape[1])
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = int(bgr.shape[1] * 3)
        msg.data = np.ascontiguousarray(bgr).tobytes()
        self.pub_annotated.publish(msg)

    # ------------------------------------------------------------------ 标注
    def _annotate(
        self,
        bgr: np.ndarray,
        tracked: TrackedDetection,
        frame: FrameDetection,
        yaw: float,
        pitch: float,
        process_ms: float,
        latency: float,
    ) -> np.ndarray:
        canvas = bgr.copy()
        mode_color = _MODE_COLOR.get(tracked.mode, _COLOR_HUD)

        # ---- 5 个槽位 ROI + 状态文字 ----
        for k in range(TARGET_COUNT):
            theta = tracked.thetas[k]
            if not math.isfinite(theta):
                continue
            center = self.geometry.target_center(float(theta))
            proj = self.geometry.project(center, yaw, pitch)
            if proj is None:
                continue
            u, v = float(proj[0]), float(proj[1])
            cam = self.geometry.camera_center(yaw, pitch)
            depth = float(np.linalg.norm(center - cam))
            if depth <= 1e-3:
                continue
            radius = max(6.0, self.geometry.fx * self.geometry.plate_size * 0.5 / depth)
            if not (math.isfinite(u) and math.isfinite(v)):
                continue
            if not (-radius <= u <= canvas.shape[1] + radius and -radius <= v <= canvas.shape[0] + radius):
                continue
            state = int(tracked.states[k])
            is_pending = tracked.pending_valid and k == tracked.pending_index
            color = _COLOR_PENDING if is_pending else (_COLOR_ACTIVE if state == TARGET_ACTIVE else _COLOR_OFF)
            thickness = 3 if (is_pending or state == TARGET_ACTIVE) else 1
            iu, iv, ir = int(round(u)), int(round(v)), int(round(radius))
            cv2.circle(canvas, (iu, iv), ir, color, thickness, cv2.LINE_AA)
            # 靶板方形 ROI（内切实框）
            half = int(round(radius * 0.72))
            cv2.rectangle(canvas, (iu - half, iv - half), (iu + half, iv + half), color, 1, cv2.LINE_AA)
            label = f"{k}:{_STATE_NAME[state]}"
            ty = iv - ir - 8 if iv - ir - 8 > 14 else iv + ir + 20
            cv2.putText(canvas, label, (iu - ir, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)
            ratio = frame.slot_ratios[k] if k < len(frame.slot_ratios) else _NAN
            if self.annotate_mode == "full" and math.isfinite(ratio):
                cv2.putText(canvas, f"r={ratio:.3f}", (iu - ir, ty + 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)

        # ---- 灯条 / 簇中心（调试用）----
        if self.draw_bars and self.annotate_mode == "full":
            for bar in frame.bars:
                cv2.circle(canvas, (int(round(bar.u)), int(round(bar.v))), 3, _COLOR_BAR, -1, cv2.LINE_AA)
            for cluster in frame.clusters:
                if cluster.count >= self.params.active_min_bars and math.isfinite(cluster.u):
                    cv2.drawMarker(canvas, (int(round(cluster.u)), int(round(cluster.v))),
                                   _COLOR_BAR, cv2.MARKER_TILTED_CROSS, 12, 1, cv2.LINE_AA)

        # ---- pending 中心十字 ----
        cu, cv_ = tracked.pending_center
        if tracked.pending_valid and math.isfinite(cu) and math.isfinite(cv_):
            iu, iv = int(round(cu)), int(round(cv_))
            cv2.drawMarker(canvas, (iu, iv), _COLOR_CROSS, cv2.MARKER_CROSS, 34, 2, cv2.LINE_AA)
            cv2.circle(canvas, (iu, iv), 5, _COLOR_CROSS, 1, cv2.LINE_AA)
            cv2.putText(canvas, f"PENDING #{tracked.pending_index} ({cu:.0f},{cv_:.0f})",
                        (iu + 18, iv - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6, _COLOR_CROSS, 2, cv2.LINE_AA)

        # ---- 左上角 HUD（图例 / FPS / 模式）：仅调试模式绘制 ----
        if self.annotate_mode == "full":
            self._draw_hud(canvas, tracked, frame, yaw, pitch, process_ms, latency, mode_color)

        # ---- 左下角时间戳：仅调试模式绘制 ----
        if self.annotate_mode == "full":
            stamp_txt = f"sim t={self._last_image_stamp:9.3f}s  {self.side}"
            cv2.putText(canvas, stamp_txt, (30, canvas.shape[0] - 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, _COLOR_HUD, 2, cv2.LINE_AA)
        return canvas

    def _draw_hud(self, canvas, tracked, frame, yaw, pitch, process_ms, latency, mode_color) -> None:
        lines = [
            ("ROBOMINI M3.2 rune detector", _COLOR_HUD),
            (f"mode={tracked.mode}  side={self.side}", mode_color),
            (f"pending={tracked.pending_valid} idx={tracked.pending_index} "
             f"conf={tracked.confidence:.2f} active={tracked.active_count} seen={tracked.consecutive}/"
             f"{self.params.debounce_frames} lost={tracked.lost}/{self.params.max_lost_frames}", _COLOR_HUD),
            (f"states=" + "".join(_STATE_SHORT[int(s)] for s in tracked.states) +
             f"  gimbal=({math.degrees(yaw):+.1f}deg,{math.degrees(pitch):+.1f}deg)", _COLOR_HUD),
            (f"proc={process_ms:.2f}ms lat={latency * 1e3:.1f}ms bars={len(frame.bars)} "
             f"clusters={len(frame.clusters)}", _COLOR_HUD),
            ("ROI: PENDING(red) ACTIVE(green) OFF(gray)   #:slot", _COLOR_OFF),
        ]
        pad_x, pad_y, line_h = 14, 12, 24
        box_w = 560
        box_h = pad_y * 2 + line_h * len(lines)
        overlay = canvas.copy()
        cv2.rectangle(overlay, (10, 10), (10 + box_w, 10 + box_h), (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.65, canvas, 0.35, 0, canvas)
        cv2.rectangle(canvas, (10, 10), (10 + box_w, 10 + box_h), (90, 90, 90), 1)
        y = 10 + pad_y + 16
        for text, color in lines:
            cv2.putText(canvas, text, (10 + pad_x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
            y += line_h

    # ------------------------------------------------------------------ 落盘
    def _maybe_save(self, image: np.ndarray, stamp: float, tracked: TrackedDetection) -> None:
        if not self.annotated_dir or self.annotated_save_rate <= 0.0:
            return
        now = self._sim_now()
        if (now - self._save_last_sim) < (1.0 / self.annotated_save_rate):
            return
        if not self._save_dir_ready:
            path = os.path.expanduser(self.annotated_dir)
            if not os.path.isabs(path):
                path = os.path.join(os.getcwd(), path)
            try:
                os.makedirs(path, exist_ok=True)
            except OSError as exc:
                self.get_logger().error(f"无法创建 annotated_dir {path!r}: {exc}（已关闭落盘）")
                self.annotated_dir = ""
                return
            self.annotated_dir = path
            self._save_dir_ready = True
        self._save_last_sim = now
        self._save_count += 1
        mode = "pending" if tracked.pending_valid else tracked.mode.lower()
        name = f"annotated_{self.side}_{mode}_{int(round(stamp * 1000)):09d}_{self._save_count:05d}.png"
        try:
            cv2.imwrite(os.path.join(self.annotated_dir, name), image)
        except Exception as exc:  # noqa: BLE001 - 落盘失败不影响主链路
            self.get_logger().warning(f"标注图落盘失败: {exc}", throttle_duration_sec=5.0)

    # ------------------------------------------------------------------ 统计
    def _on_stats(self) -> None:
        now = self._sim_now()
        elapsed = (now - self._stat_last_sim) if self._stat_last_sim is not None else self.stats_period
        if elapsed <= 1e-6:
            elapsed = self.stats_period
        fps = self._stat_frames / elapsed
        proc_avg = (self._proc_ms_sum / self._stat_frames) if self._stat_frames else 0.0
        lat_ms = (self._lat_sum / self._lat_n * 1e3) if self._lat_n else 0.0
        ratio = (self._stat_pending / self._stat_frames * 100.0) if self._stat_frames else 0.0
        tracked = self.tracker.last_output
        mode = tracked.mode if tracked is not None else "INIT"
        conf = tracked.confidence if tracked is not None else 0.0
        self.get_logger().info(
            f"[detector] fps={fps:5.1f} proc avg={proc_avg:5.2f}ms max={self._proc_ms_max:5.2f}ms "
            f"lat={lat_ms:5.1f}ms mode={mode} pending={ratio:5.1f}% conf={conf:.2f} "
            f"frames={self._frame_count}"
            + (f" saved={self._save_count}" if self.annotated_dir else "")
        )
        self._stat_last_sim = now
        self._stat_frames = 0
        self._stat_pending = 0
        self._proc_ms_sum = 0.0
        self._proc_ms_max = 0.0
        self._lat_sum = 0.0
        self._lat_n = 0

    # ------------------------------------------------------------------ 清理
    def destroy_node(self) -> bool:
        if self._frame_count:
            self.get_logger().info(
                f"detector_node 结束: 处理 {self._frame_count} 帧，落盘标注 {self._save_count} 张"
            )
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
