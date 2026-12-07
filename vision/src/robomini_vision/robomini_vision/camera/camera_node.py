"""相机采集与实时显示节点（M3.1 / 中期考核第 ② 题）。

职责
----
* 订阅 ``/camera/image_raw``（sensor_msgs/Image，仿真 1280×720 rgb8@60 Hz）与
  ``/camera/camera_info``（K / D）；
* 按 ``max_rate`` 节流后把**原始画面**转发到 ``/vision/image_view``，供检测节点 /
  录包 / 外部工具使用；
* ``display:=true`` 时尝试打开 OpenCV 窗口实时显示（窗口不可用时自动跳过、不报错）；
* ``record_mp4:=true`` 时按 ``record_fps`` 把带时间戳的画面写成 mp4 到 ``record_dir``；
* 1 Hz 打印统计：处理 fps、采集→发布延迟（用 ``get_clock()`` 仿真时间统计）、节流/丢帧数。

参数全部来自 ``config/sim.yaml`` 的 ``camera_node`` 段（禁止硬编码）。
"""

from __future__ import annotations

import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

__all__ = ["CameraNode", "main"]

#: sensor_msgs/Image.encoding -> cv2 颜色转换（None 表示本身就是 BGR）
_ENCODING_TO_CV = {
    "rgb8": cv2.COLOR_RGB2BGR,
    "bgr8": None,
    "rgba8": cv2.COLOR_RGBA2BGR,
    "bgra8": cv2.COLOR_BGRA2BGR,
    "mono8": cv2.COLOR_GRAY2BGR,
}

_CHANNELS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}


def sim_time_of(msg) -> float:
    """header.stamp -> 秒。"""
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


def image_to_bgr(msg: Image) -> np.ndarray:
    """sensor_msgs/Image -> BGR ndarray（失败抛 ValueError，由调用方降级处理）。"""
    encoding = (msg.encoding or "bgr8").lower()
    channels = _CHANNELS.get(encoding)
    if channels is None:
        raise ValueError(f"不支持的图像编码 {msg.encoding!r}")
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    expected = int(msg.height) * int(msg.width) * channels
    if buf.size < expected:
        raise ValueError(f"图像数据长度 {buf.size} < 期望 {expected}（{msg.width}×{msg.height}@{encoding}）")
    buf = buf[:expected].reshape(int(msg.height), int(msg.width), channels)
    if channels == 1:
        return cv2.cvtColor(buf, cv2.COLOR_GRAY2BGR)
    conv = _ENCODING_TO_CV[encoding]
    return buf.copy() if conv is None else cv2.cvtColor(buf, conv)


def _sensor_qos(depth: int = 1) -> QoSProfile:
    """相机类话题统一 best_effort + depth=1（只保留最新帧，避免延迟积压）。"""
    return QoSProfile(
        depth=int(depth),
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT,
    )


class CameraNode(Node):
    """订阅相机、转发/显示/录像 + 延迟统计。"""

    def __init__(self) -> None:
        super().__init__("camera_node")

        # ---------------------------------------------------------------- 参数
        self.declare_parameter("side", "blue")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("info_topic", "/camera/camera_info")
        self.declare_parameter("view_topic", "/vision/image_view")
        self.declare_parameter("display", True)
        self.declare_parameter("max_rate", 60.0)
        self.declare_parameter("record_dir", "evidence")
        self.declare_parameter("record_mp4", False)
        self.declare_parameter("record_fps", 30.0)
        self.declare_parameter("window_name", "ROBOMINI vision")
        self.declare_parameter("stats_period", 1.0)

        self.side = str(self.get_parameter("side").value)
        self.image_topic = str(self.get_parameter("image_topic").value)
        self.view_topic = str(self.get_parameter("view_topic").value)
        self.window_name = str(self.get_parameter("window_name").value)
        self.max_rate = max(0.0, float(self.get_parameter("max_rate").value))
        self.record_fps = max(1.0, float(self.get_parameter("record_fps").value))
        self.stats_period = max(0.2, float(self.get_parameter("stats_period").value))
        self._min_period = (1.0 / self.max_rate) if self.max_rate > 0.0 else 0.0

        # ---------------------------------------------------------------- 状态
        self._last_proc_sim = -1e9
        self._received = 0
        self._processed = 0
        self._throttled = 0
        self._bad_frames = 0
        self._stat_frames = 0
        self._stat_dropped = 0
        self._stat_last_sim = None
        self._lat_sum = 0.0
        self._lat_max = 0.0
        self._lat_n = 0
        self._proc_ms_sum = 0.0
        self._camera_info_logged = False
        self._display_ok = False
        self._show_error_logged = False
        self._has_display_env = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))

        # 录像
        self._writer = None
        self._record_path = None
        self._record_last_sim = -1e9
        self._record_frames = 0
        self._record_ok = False
        self._record_dir_warned = False

        # ---------------------------------------------------------------- 通信
        qos = _sensor_qos(1)
        self.create_subscription(Image, self.image_topic, self._on_image, qos)
        self.create_subscription(CameraInfo, str(self.get_parameter("info_topic").value), self._on_info, qos)
        self.pub_view = self.create_publisher(Image, self.view_topic, qos)

        # ---------------------------------------------------------------- 显示/录像
        self._display_requested = bool(self.get_parameter("display").value)
        if self._display_requested:
            self._init_display()
        if bool(self.get_parameter("record_mp4").value):
            self._record_ok = True

        self.create_timer(self.stats_period, self._on_stats)

        self.get_logger().info(
            f"camera_node 启动: side={self.side} 输入={self.image_topic} 输出={self.view_topic} "
            f"max_rate={self.max_rate:.0f}Hz display={'try' if self._display_requested else 'off'} "
            f"record={'on' if self._record_ok else 'off'}"
        )

    # ------------------------------------------------------------------ 工具
    def _sim_now(self) -> float:
        """当前仿真时刻（use_sim_time=true 时即 /clock）。"""
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _resolve_record_dir(self) -> str:
        raw = str(self.get_parameter("record_dir").value).strip()
        path = os.path.expanduser(raw) if raw else os.path.join(os.getcwd(), "evidence")
        if not os.path.isabs(path):
            path = os.path.join(os.getcwd(), path)
        return path

    # ------------------------------------------------------------------ 回调
    def _on_info(self, msg: CameraInfo) -> None:
        if self._camera_info_logged:
            return
        self._camera_info_logged = True
        k = list(msg.k)
        d = list(msg.d)
        self.get_logger().info(
            f"camera_info: {msg.width}×{msg.height} K=[{k[0]:.2f}, {k[2]:.2f}, {k[4]:.2f}, {k[5]:.2f}] "
            f"D={[round(v, 5) for v in d[:4]]} frame_id={msg.header.frame_id!r}"
        )

    def _on_image(self, msg: Image) -> None:
        self._received += 1
        now = self._sim_now()
        if self._min_period > 0.0 and (now - self._last_proc_sim) < self._min_period:
            self._throttled += 1
            return
        self._last_proc_sim = now

        t0 = time.perf_counter()
        # ① 原始画面转发（不做编码转换，保持原样，供外部工具复现）
        self.pub_view.publish(msg)

        # ② 统计：采集→发布延迟 = 当前仿真时刻 - 图像时间戳
        stamp = sim_time_of(msg)
        latency = now - stamp if stamp > 0.0 else 0.0
        if 0.0 <= latency < 10.0:  # 过滤 world reset / 无 /clock 的异常值
            self._lat_sum += latency
            self._lat_max = max(self._lat_max, latency)
            self._lat_n += 1
        self._processed += 1
        self._stat_frames += 1

        # ③ 显示 / 录像（异常不影响主链路）
        if self._display_requested and self._display_ok:
            self._show(msg)
        if self._record_ok:
            self._record(msg, stamp)
        self._proc_ms_sum += (time.perf_counter() - t0) * 1e3

    # ------------------------------------------------------------------ 显示
    def _init_display(self) -> None:
        if not self._has_display_env:
            self.get_logger().warning(
                "display:=true 但窗口不可用（DISPLAY/WAYLAND_DISPLAY 未设置），自动跳过窗口显示"
            )
            return
        try:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            cv2.resizeWindow(self.window_name, 960, 540)
            self._display_ok = True
            self.get_logger().info(f"已打开显示窗口 {self.window_name!r}")
        except Exception as exc:  # noqa: BLE001 - 无 GUI 版 OpenCV 等
            self.get_logger().warning(f"无法创建显示窗口，自动跳过显示: {exc}")

    def _show(self, msg: Image) -> None:
        try:
            frame = image_to_bgr(msg)
            latency = max(0.0, self._sim_now() - sim_time_of(msg))
            cv2.putText(
                frame, f"{msg.width}x{msg.height} {msg.encoding} lat={latency * 1e3:.1f}ms",
                (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA,
            )
            cv2.imshow(self.window_name, frame)
            cv2.waitKey(1)
        except Exception as exc:  # noqa: BLE001 - 显示失败降级为不可用
            self._display_ok = False
            if not self._show_error_logged:
                self._show_error_logged = True
                self.get_logger().warning(f"显示失败，已关闭窗口显示: {exc}")
                self._destroy_display()

    def _destroy_display(self) -> None:
        try:
            cv2.destroyWindow(self.window_name)
        except Exception:  # noqa: BLE001 - 窗口不存在时忽略
            pass

    # ------------------------------------------------------------------ 录像
    def _open_writer(self, width: int, height: int) -> bool:
        record_dir = self._resolve_record_dir()
        try:
            os.makedirs(record_dir, exist_ok=True)
        except OSError as exc:
            if not self._record_dir_warned:
                self._record_dir_warned = True
                self.get_logger().error(f"无法创建录像目录 {record_dir!r}: {exc}（已关闭录像）")
            self._record_ok = False
            return False
        stamp_txt = time.strftime("%Y%m%d_%H%M%S")
        self._record_path = os.path.join(record_dir, f"camera_{self.side}_{stamp_txt}.mp4")
        writer = cv2.VideoWriter(
            self._record_path, cv2.VideoWriter_fourcc(*"mp4v"), self.record_fps, (int(width), int(height))
        )
        if not writer.isOpened():
            self.get_logger().error(f"无法创建 mp4 {self._record_path!r}（已关闭录像）")
            self._record_ok = False
            return False
        self._writer = writer
        self.get_logger().info(
            f"开始录像: {self._record_path} ({width}×{height} @ {self.record_fps:.0f} fps)"
        )
        return True

    def _record(self, msg: Image, stamp: float) -> None:
        now = self._sim_now()
        if (now - self._record_last_sim) < (1.0 / self.record_fps):
            return
        self._record_last_sim = now
        try:
            frame = image_to_bgr(msg)
        except ValueError:
            self._bad_frames += 1
            return
        height, width = frame.shape[:2]
        if self._writer is None and not self._open_writer(width, height):
            return
        if self._writer is None:
            return
        # 带时间戳画面：仿真时刻 + 分辨率 + 延迟
        latency = max(0.0, now - stamp) * 1e3 if stamp > 0.0 else 0.0
        text = f"t={stamp:9.3f}s {width}x{height} lat={latency:.1f}ms"
        cv2.putText(frame, text, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2, cv2.LINE_AA)
        self._writer.write(frame)
        self._record_frames += 1

    # ------------------------------------------------------------------ 统计
    def _on_stats(self) -> None:
        now = self._sim_now()
        elapsed = (now - self._stat_last_sim) if self._stat_last_sim is not None else self.stats_period
        if elapsed <= 1e-6:
            elapsed = self.stats_period
        fps = self._stat_frames / elapsed
        lat_ms = (self._lat_sum / self._lat_n * 1e3) if self._lat_n else 0.0
        lat_max_ms = self._lat_max * 1e3
        proc_ms = (self._proc_ms_sum / self._stat_frames) if self._stat_frames else 0.0
        self.get_logger().info(
            f"[camera] fps={fps:5.1f} 采集→发布延迟 avg={lat_ms:5.1f}ms max={lat_max_ms:5.1f}ms "
            f"处理={proc_ms:4.1f}ms recv={self._received} pub={self._processed} "
            f"throttle={self._throttled} bad={self._bad_frames}"
            + (f" 录像帧={self._record_frames} 文件={self._record_path}" if self._record_ok else "")
        )
        # 重新开始统计窗口
        self._stat_last_sim = now
        self._stat_frames = 0
        self._stat_dropped = 0
        self._lat_sum = 0.0
        self._lat_max = 0.0
        self._lat_n = 0
        self._proc_ms_sum = 0.0

    # ------------------------------------------------------------------ 清理
    def destroy_node(self) -> bool:
        if self._writer is not None:
            self._writer.release()
            self.get_logger().info(f"录像结束: {self._record_path}（{self._record_frames} 帧）")
            self._writer = None
        if self._display_ok:
            self._destroy_display()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraNode()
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
