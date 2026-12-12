#!/usr/bin/env python3
"""现实相机 2D 跟随检测节点（方案 A，不依赖真实靶/云台/相机标定）。

输入：现实相机 JPEG 压缩流（默认 ``/camera/image_raw/compressed``）。
输出：``/vision/annotated``（真实画面 + 二维跟随标注）+ 可选本地窗口。

二维跟随思路（无真实物理参数时的近似方案）：

1. 在灰度图上检测圆盘中心毂/中心圆（Hough 圆，带时间平滑）；
2. 用已有 HSV 灯条检测/聚类结果确定 pending 簇，取其相对圆心的方位作为相位；
3. 以圆心 + 半径 × ``ring_ratio`` 画出 5 个槽位，槽位随圆盘平移/缩放/旋转；
4. 每个槽位内统计灯条 mask 亮比，给出 PENDING/ACTIVE/OFF 近似状态。

**不是** 3D 位姿/PnP：仅图像平面二维跟随；不启动云台/发射/火控。
"""

from __future__ import annotations

import itertools
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from robomini_vision.detector.detection import (
    DetectorParams,
    cluster_bars,
    find_bars,
    hsv_mask,
)
from robomini_vision_interfaces.msg import RuneDetection

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
from real.mono_vision import MonoParams, mono_mask  # noqa: E402

__all__ = ["RealDiskTracker", "RealDetectorNode", "main"]

_NAN = float("nan")
_COLOR_HUB = (0, 255, 0)
_COLOR_PENDING = (0, 0, 255)
_COLOR_ACTIVE = (0, 220, 0)
_COLOR_OFF = (150, 150, 150)
_COLOR_CROSS = (0, 255, 255)
_STATE_OFF, _STATE_PENDING, _STATE_ACTIVE = 0, 1, 2


class RealDiskTracker:
    """图像平面二维圆盘跟踪 + 5 槽位近似标注。"""

    def __init__(self, params: DetectorParams, ring_ratio: float = 2.5,
                 hub_min_frac: float = 0.03, hub_max_frac: float = 0.22,
                 hough_param1: float = 100.0, hough_param2: float = 45.0,
                 slot_radius_frac: float = 0.45, hough_scale: float = 0.5) -> None:
        self.params = params
        self.ring_ratio = max(0.8, float(ring_ratio))
        self.hub_min_frac = max(0.01, float(hub_min_frac))
        self.hub_max_frac = max(self.hub_min_frac + 0.01, float(hub_max_frac))
        self.hough_param1 = float(hough_param1)
        self.hough_param2 = float(hough_param2)
        self.slot_radius_frac = max(0.1, float(slot_radius_frac))
        self.hough_scale = min(1.0, max(0.25, float(hough_scale)))
        self._last = None          # (cx, cy, r)
        self._phase = 0.0
        self._lost = 0

    # ------------------------------------------------------------------ 圆检测
    def _hough_input(self, bgr: np.ndarray):
        """1280×720 全图 Hough 很慢；默认缩到 0.5 再检测，坐标还原。"""
        if self.hough_scale >= 0.999:
            return bgr, 1.0
        h, w = bgr.shape[:2]
        small = cv2.resize(bgr, (max(1, int(w * self.hough_scale)), max(1, int(h * self.hough_scale))),
                           interpolation=cv2.INTER_AREA)
        return small, 1.0 / self.hough_scale

    def _find_hub(self, bgr: np.ndarray):
        src, inv_scale = self._hough_input(bgr)
        h, w = src.shape[:2]
        gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
        gray = cv2.medianBlur(gray, 5)
        min_r = max(6, int(min(h, w) * self.hub_min_frac))
        max_r = max(min_r + 2, int(min(h, w) * self.hub_max_frac))
        circles = cv2.HoughCircles(
            gray, cv2.HOUGH_GRADIENT, dp=1.2, minDist=max(20, min_r),
            param1=self.hough_param1, param2=self.hough_param2,
            minRadius=min_r, maxRadius=max_r,
        )
        if circles is None:
            return None
        yy, xx = np.ogrid[:h, :w]
        best = None
        for x, y, r in np.round(circles[0]).astype(int).tolist():
            m = (xx - x) ** 2 + (yy - y) ** 2 <= r * r
            if not m.any():
                continue
            inner = float(gray[m].mean())
            annulus = ((xx - x) ** 2 + (yy - y) ** 2 <= (r * 1.5) ** 2) & ~m
            outer = float(gray[annulus].mean()) if annulus.any() else 255.0
            contrast = outer - inner
            if contrast < 8.0:  # 中心应明显暗于周围
                continue
            score = contrast + 0.2 * r
            if self._last is not None:
                score -= 0.6 * math.hypot(x - self._last[0], y - self._last[1])
                score -= 0.3 * abs(r - self._last[2])
            if best is None or score > best[0]:
                best = (score, x, y, r)
        if best is None:
            return None
        _, x, y, r = best
        x = float(x) * inv_scale
        y = float(y) * inv_scale
        r = float(r) * inv_scale
        if self._last is not None:
            a = 0.5
            self._last = (
                a * x + (1 - a) * self._last[0],
                a * y + (1 - a) * self._last[1],
                a * r + (1 - a) * self._last[2],
            )
        else:
            self._last = (x, y, r)
        return self._last

    # ------------------------------------------------------------------ 五靶板检测
    def _find_plates(self, bgr: np.ndarray):
        """尝试检测 5 个靶板圆并拟合盘心；失败返回 None。"""
        src, inv_scale = self._hough_input(bgr)
        h, w = src.shape[:2]
        gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
        gray = cv2.medianBlur(gray, 5)
        min_r = max(6, int(min(h, w) * 0.025))
        max_r = max(min_r + 2, int(min(h, w) * 0.18))
        circles = cv2.HoughCircles(
            gray, cv2.HOUGH_GRADIENT, dp=1.2, minDist=max(15, min_r),
            param1=self.hough_param1, param2=max(20.0, self.hough_param2 - 10.0),
            minRadius=min_r, maxRadius=max_r,
        )
        if circles is None:
            return None
        cands = [(int(round(x * inv_scale)), int(round(y * inv_scale)), int(round(r * inv_scale)))
                 for x, y, r in np.round(circles[0]).astype(int).tolist()]
        cands = cands[:12]
        if len(cands) < 5:
            return None
        best = None
        for combo in itertools.combinations(cands, 5):
            xs = np.array([c[0] for c in combo], dtype=float)
            ys = np.array([c[1] for c in combo], dtype=float)
            rs = np.array([c[2] for c in combo], dtype=float)
            cx, cy = float(xs.mean()), float(ys.mean())
            ds = np.hypot(xs - cx, ys - cy)
            if ds.mean() < 1e-3:
                continue
            ring_rms = float(np.sqrt(np.mean((ds - ds.mean()) ** 2)) / ds.mean())
            r_std = float(rs.std() / max(1e-3, rs.mean()))
            # 五个点应覆盖一周；相邻角度间隔不能过于集中
            ang = np.sort(np.arctan2(ys - cy, xs - cx))
            gaps = np.diff(np.concatenate([ang, [ang[0] + 2 * math.pi]]))
            coverage = float(gaps.max() / (2 * math.pi))
            if ring_rms > 0.22 or r_std > 0.45 or coverage > 0.45:
                continue
            score = ring_rms + 0.6 * r_std + 0.5 * coverage
            if best is None or score < best[0]:
                best = (score, (cx, cy), ds.mean(), combo)
        if best is None:
            return None
        _, (cx, cy), ring_r, combo = best
        # 按极角排序（图像 y 向下，保持统一顺时针）
        plates = sorted(combo, key=lambda c: math.atan2(c[1] - cy, c[0] - cx))
        return (cx, cy, ring_r), plates

    # ------------------------------------------------------------------ 单帧
    def process(self, bgr: np.ndarray, mask: np.ndarray | None = None):
        """返回 (annotated, states, pending, active_count, hub)。

        ``mask`` 由节点按 color_mode 生成：彩色模式为 HSV，黑白模式为
        ``mono_mask``；不传时保持原彩色算法行为。
        """
        h, w = bgr.shape[:2]
        if mask is not None and mask.shape[:2] != (h, w):
            raise ValueError("mask 尺寸与图像不一致")
        plates = self._find_plates(bgr)
        hub = self._find_hub(bgr)
        if mask is None:
            mask = hsv_mask(bgr, self.params.hsv_ranges(), self.params.morph_kernel)
        bars = find_bars(mask, self.params)
        clusters = sorted(cluster_bars(bars, self.params.cluster_distance),
                          key=lambda c: (c.count, c.area), reverse=True)

        out = bgr.copy()
        if hub is None:
            for c in clusters:
                cv2.circle(out, (int(c.u), int(c.v)), 12, _COLOR_CROSS, 1)
            return out, [_STATE_OFF] * 5, None, 0, None

        cx, cy, hr = hub
        ring = hr * self.ring_ratio
        pending = None
        far_pending = None
        for c in clusters:
            if c.count < self.params.pending_min_bars:
                continue
            if pending is None:
                pending = c
            if math.hypot(c.u - cx, c.v - cy) > 0.5 * ring:
                far_pending = c
                break
        if far_pending is not None:
            pending = far_pending
            self._phase = math.atan2(pending.v - cy, pending.u - cx)
            self._lost = 0
        elif pending is not None:
            # 圆盘在画面中较小时，pending 簇可能靠近圆心；仍保留 PENDING 显示，相位沿用上次
            self._lost = 0
        else:
            self._lost += 1

        states = [_STATE_OFF] * 5
        slot_ratios = []
        if plates is not None:
            (pcx, pcy, pring), plate_list = plates
            cx, cy = pcx, pcy
            # 以检测到的 5 个靶板中心为槽位；按极角排序后，把 pending 簇所在槽位转到索引 0
            if pending is not None:
                angles = [math.atan2(p[1] - cy, p[0] - cx) for p in plate_list]
                # plate_list 已按角度排序；找最近的槽位
                kbest = min(range(5), key=lambda k: math.hypot(
                    plate_list[k][0] - pending.u, plate_list[k][1] - pending.v))
                plate_list = plate_list[kbest:] + plate_list[:kbest]
            rad = max(8, int(pring * 0.20))
            for k, (u, v, _r) in enumerate(plate_list):
                roi = np.zeros((h, w), np.uint8)
                cv2.circle(roi, (int(u), int(v)), rad, 255, -1)
                lit = float((mask[roi > 0] > 0).mean()) if (roi > 0).any() else 0.0
                slot_ratios.append(lit)
                if k == 0 and pending is not None:
                    state = _STATE_PENDING
                elif lit >= self.params.slot_lit_ratio_active:
                    state = _STATE_ACTIVE
                else:
                    state = _STATE_OFF
                states[k] = state
                color = {_STATE_PENDING: _COLOR_PENDING, _STATE_ACTIVE: _COLOR_ACTIVE}.get(state, _COLOR_OFF)
                thickness = 3 if state != _STATE_OFF else 1
                cv2.circle(out, (int(u), int(v)), rad, color, thickness)
                cv2.putText(out, f"{k}:{['OFF', 'PENDING', 'ACTIVE'][state]}",
                            (int(u) - rad, int(v) - rad - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv2.LINE_AA)
            cv2.circle(out, (int(cx), int(cy)), int(pring), _COLOR_HUB, 1)
        else:
            cv2.circle(out, (int(cx), int(cy)), int(hr), _COLOR_HUB, 2)
            for k in range(5):
                ang = self._phase + k * 2.0 * math.pi / 5.0
                u = int(cx + ring * math.cos(ang))
                v = int(cy + ring * math.sin(ang))
                rad = max(8, int(hr * self.slot_radius_frac))
                roi = np.zeros((h, w), np.uint8)
                cv2.circle(roi, (u, v), rad, 255, -1)
                lit = float((mask[roi > 0] > 0).mean()) if (roi > 0).any() else 0.0
                slot_ratios.append(lit)
                if k == 0 and pending is not None:
                    state = _STATE_PENDING
                elif lit >= self.params.slot_lit_ratio_active:
                    state = _STATE_ACTIVE
                else:
                    state = _STATE_OFF
                states[k] = state
                color = {_STATE_PENDING: _COLOR_PENDING, _STATE_ACTIVE: _COLOR_ACTIVE}.get(state, _COLOR_OFF)
                thickness = 3 if state != _STATE_OFF else 1
                cv2.circle(out, (u, v), rad, color, thickness)
                cv2.putText(out, f"{k}:{['OFF', 'PENDING', 'ACTIVE'][state]}",
                            (u - rad, v - rad - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv2.LINE_AA)
        if pending is not None:
            cv2.drawMarker(out, (int(pending.u), int(pending.v)), _COLOR_CROSS,
                           cv2.MARKER_CROSS, 28, 2, cv2.LINE_AA)
        active = sum(1 for s in states if s == _STATE_ACTIVE)
        return out, states, pending, active, (cx, cy, hr)


class RealDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("real_detector_node")
        # 输入/输出
        self.declare_parameter("color_mode", "mono")  # mono: OV9281; color: 原 HSV
        self.declare_parameter("side", "blue")
        self.declare_parameter("image_topic", "/camera/image_raw/compressed")
        self.declare_parameter("image_compressed", True)
        self.declare_parameter("annotated_topic", "/vision/annotated")
        self.declare_parameter("display", True)
        self.declare_parameter("window_name", "ROBOMINI annotated")
        self.declare_parameter("max_rate", 20.0)
        self.declare_parameter("stats_period", 1.0)
        #: 黑白相机灰度灯条参数（到货后按实车画面整定；unknown 不写死）
        self.declare_parameter("mono_threshold_mode", "otsu")  # otsu/fixed/adaptive
        self.declare_parameter("mono_threshold", 180)
        self.declare_parameter("mono_invert", False)
        self.declare_parameter("mono_blur_kernel", 3)
        self.declare_parameter("mono_clahe_clip_limit", 0.0)
        self.declare_parameter("mono_clahe_grid", 8)
        self.declare_parameter("mono_adaptive_block", 31)
        self.declare_parameter("mono_adaptive_c", -5.0)
        self.declare_parameter("mono_morph_kernel", 0)
        self.declare_parameter("mono_morph_mode", "open")
        # HSV / 灯条（color 模式使用；mono 模式忽略颜色阈值）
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
        # 二维跟随
        self.declare_parameter("ring_ratio", 2.5)
        self.declare_parameter("hub_min_frac", 0.03)
        self.declare_parameter("hub_max_frac", 0.22)
        self.declare_parameter("hough_param1", 100.0)
        self.declare_parameter("hough_param2", 45.0)
        self.declare_parameter("slot_radius_frac", 0.45)
        self.declare_parameter("hough_scale", 0.5)  # 1280→640 再 Hough；TBD 可调

        self.color_mode = str(self.get_parameter("color_mode").value).strip().lower()
        if self.color_mode not in ("mono", "color"):
            raise ValueError("color_mode 只能是 mono / color")
        self.side = str(self.get_parameter("side").value)
        self.image_compressed = bool(self.get_parameter("image_compressed").value)
        self.max_rate = max(0.0, float(self.get_parameter("max_rate").value))
        self.stats_period = max(0.2, float(self.get_parameter("stats_period").value))
        self.display_requested = bool(self.get_parameter("display").value)
        self.window_name = str(self.get_parameter("window_name").value)

        self.params = DetectorParams(
            side=self.side,
            hsv_lower_blue=self._lp("hsv_lower_blue"), hsv_upper_blue=self._lp("hsv_upper_blue"),
            hsv_lower_red=self._lp("hsv_lower_red"), hsv_upper_red=self._lp("hsv_upper_red"),
            hsv_lower_red2=self._lp("hsv_lower_red2"), hsv_upper_red2=self._lp("hsv_upper_red2"),
            bar_area_min=int(self.get_parameter("bar_area_min").value),
            bar_area_max=int(self.get_parameter("bar_area_max").value),
            bar_min_side=float(self.get_parameter("bar_min_side").value),
            bar_max_side=float(self.get_parameter("bar_max_side").value),
            bar_max_aspect=float(self.get_parameter("bar_max_aspect").value),
            morph_kernel=int(self.get_parameter("morph_kernel").value),
            cluster_distance=float(self.get_parameter("cluster_distance").value),
            pending_min_bars=int(self.get_parameter("pending_min_bars").value),
            active_min_bars=int(self.get_parameter("active_min_bars").value),
            slot_lit_ratio_pending=float(self.get_parameter("slot_lit_ratio_pending").value),
            slot_lit_ratio_active=float(self.get_parameter("slot_lit_ratio_active").value),
        )
        self.mono_params = MonoParams(
            threshold_mode=str(self.get_parameter("mono_threshold_mode").value),
            threshold=int(self.get_parameter("mono_threshold").value),
            invert=bool(self.get_parameter("mono_invert").value),
            blur_kernel=int(self.get_parameter("mono_blur_kernel").value),
            clahe_clip_limit=float(self.get_parameter("mono_clahe_clip_limit").value),
            clahe_grid=int(self.get_parameter("mono_clahe_grid").value),
            adaptive_block=int(self.get_parameter("mono_adaptive_block").value),
            adaptive_c=float(self.get_parameter("mono_adaptive_c").value),
            morph_kernel=int(self.get_parameter("mono_morph_kernel").value),
            morph_mode=str(self.get_parameter("mono_morph_mode").value),
        )
        self.tracker = RealDiskTracker(
            self.params,
            ring_ratio=float(self.get_parameter("ring_ratio").value),
            hub_min_frac=float(self.get_parameter("hub_min_frac").value),
            hub_max_frac=float(self.get_parameter("hub_max_frac").value),
            hough_param1=float(self.get_parameter("hough_param1").value),
            hough_param2=float(self.get_parameter("hough_param2").value),
            slot_radius_frac=float(self.get_parameter("slot_radius_frac").value),
            hough_scale=float(self.get_parameter("hough_scale").value),
        )

        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_ann = self.create_publisher(Image, str(self.get_parameter("annotated_topic").value), qos)
        self.pub_det = self.create_publisher(RuneDetection, "/vision/rune_detection", 10)
        if self.image_compressed:
            self.create_subscription(CompressedImage, str(self.get_parameter("image_topic").value),
                                     self._on_compressed, qos)
        else:
            self.create_subscription(Image, str(self.get_parameter("image_topic").value), self._on_image, qos)
        self._last_t = -1e9
        self._frames = 0
        self._fps_t0 = time.time()
        self._fps_frames = 0
        self._display_ok = False
        if self.display_requested and (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            try:
                cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
                cv2.resizeWindow(self.window_name, 960, 540)
                self._display_ok = True
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(f"无法创建标注窗口: {exc}")
        self.create_timer(self.stats_period, self._stats)
        self.get_logger().info(
            f"real_detector_node: image={self.get_parameter('image_topic').value} "
            f"color_mode={self.color_mode} compressed={self.image_compressed} "
            f"display={self._display_ok} ring_ratio={self.get_parameter('ring_ratio').value}"
        )

    def _lp(self, name):
        return [int(v) for v in list(self.get_parameter(name).value)]

    def _throttle(self) -> bool:
        t = time.time()
        if self.max_rate > 0.0 and (t - self._last_t) < 1.0 / self.max_rate:
            return False
        self._last_t = t
        return True

    def _on_compressed(self, msg: CompressedImage) -> None:
        if not self._throttle():
            return
        bgr = cv2.imdecode(np.frombuffer(bytes(msg.data), dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is not None:
            self._process(bgr, msg.header)

    def _on_image(self, msg: Image) -> None:
        if not self._throttle():
            return
        ch = 3
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        bgr = buf[: int(msg.height) * int(msg.width) * ch].reshape(int(msg.height), int(msg.width), ch)
        self._process(np.ascontiguousarray(bgr), msg.header)

    def _process(self, bgr, header) -> None:
        mask = None
        if self.color_mode == "mono":
            mask = mono_mask(bgr, self.mono_params)
        annotated, states, pending, active, hub = self.tracker.process(bgr, mask=mask)
        self._frames += 1
        self._fps_frames += 1
        out = Image()
        out.header = header
        out.height, out.width = annotated.shape[:2]
        out.encoding = "bgr8"
        out.is_bigendian = 0
        out.step = out.width * 3
        out.data = annotated.tobytes()
        self.pub_ann.publish(out)
        det = RuneDetection()
        det.header = header
        det.states = [int(s) for s in states]
        det.pending_valid = pending is not None
        det.pending_index = 0 if pending is not None else 255
        det.pending_center = [float(pending.u), float(pending.v)] if pending is not None else [_NAN, _NAN]
        det.slot_centers = [_NAN] * 10
        det.theta = [_NAN] * 5
        det.active_count = int(active)
        det.confidence = 0.5 if pending is not None else 0.0
        self.pub_det.publish(det)
        if self._display_ok:
            try:
                cv2.imshow(self.window_name, annotated)
                cv2.waitKey(1)
            except Exception as exc:  # noqa: BLE001
                self._display_ok = False
                self.get_logger().warning(f"标注窗口显示失败，已关闭: {exc}")

    def _stats(self) -> None:
        now = time.time()
        dt = max(1e-6, now - self._fps_t0)
        fps = self._fps_frames / dt
        self._fps_t0 = now
        self._fps_frames = 0
        self.get_logger().info(f"[real-detector] fps={fps:.1f} frames={self._frames}")

    def close(self) -> None:
        if self._display_ok:
            try:
                cv2.destroyWindow(self.window_name)
            except Exception:  # noqa: BLE001
                pass


def main() -> None:
    rclpy.init()
    node = None
    try:
        node = RealDetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
