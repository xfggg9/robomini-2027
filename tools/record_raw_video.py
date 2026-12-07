#!/usr/bin/env python3
"""录制**原始相机画面**为平滑 mp4（无任何叠加/文字/标注）。

用于交付「未剪辑、仅原始画面」的演示视频。直接从 `/camera/image_raw`
（或任意 Image 话题）取帧，用 30 fps 定时器写帧（无新帧时重复上一帧），
通过 ffmpeg 管道编码 H.264，保证**恒定 30 fps、时长=真实时长、无卡顿**。

与 `tools/record_topic_video.py` 的区别：
* 本工具走 ffmpeg 子进程（libx264），编码效率高、适合 1280×720@30fps；
* 只做像素拷贝，不绘制任何文字/框/面板。

用法（先 source tools/ros_env.sh）::

    python3 tools/record_raw_video.py --topic /camera/image_raw \
        --out submission/videos/01_仿真原始画面.mp4 --fps 30 --duration 95
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

_CHANNELS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}


class RawRecorder(Node):
    def __init__(self, topic: str, out: str, fps: float, duration: float) -> None:
        super().__init__("record_raw_video")
        self.out = out
        self.fps = max(1.0, fps)
        self.duration = max(0.0, duration)
        self.proc = None
        self.frames = 0
        self.latest = None
        self.start_wall = time.time()
        self.finished = False
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, topic, self._on_image, qos)
        self.create_timer(1.0 / self.fps, self._tick)
        self.get_logger().info(f"raw recorder: topic={topic} -> {out} @{self.fps:.0f}fps, {self.duration:.0f}s")

    def _on_image(self, msg: Image) -> None:
        enc = (msg.encoding or "bgr8").lower()
        ch = _CHANNELS.get(enc)
        if ch is None:
            return
        buf = np.frombuffer(bytes(msg.data), np.uint8)
        expected = int(msg.height) * int(msg.width) * ch
        if buf.size < expected:
            return
        frame = buf[:expected].reshape(int(msg.height), int(msg.width), ch)
        if ch == 1:
            frame = np.repeat(frame[:, :, None], 3, axis=2)
        elif enc == "rgb8":
            frame = frame[:, :, ::-1]
        elif enc in ("rgba8", "bgra8"):
            frame = frame[:, :, :3]
            if enc == "rgba8":
                frame = frame[:, :, ::-1]
        self.latest = np.ascontiguousarray(frame)

    def _open(self, h: int, w: int) -> bool:
        os.makedirs(os.path.dirname(os.path.abspath(self.out)) or ".", exist_ok=True)
        cmd = [
            "ffmpeg", "-y", "-loglevel", "error",
            "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{w}x{h}", "-r", str(int(self.fps)),
            "-i", "-",
            "-an", "-c:v", "libx264", "-preset", "ultrafast", "-crf", "20",
            "-pix_fmt", "yuv420p", "-r", str(int(self.fps)),
            "-movflags", "+faststart", self.out,
        ]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        self.get_logger().info(f"开始录制 {w}x{h}@{self.fps:.0f}fps -> {self.out}")
        return True

    def _tick(self) -> None:
        if self.latest is None:
            if time.time() - self.start_wall > 20.0:
                self.get_logger().error("20 s 内无图像，退出")
                self.finished = True
            return
        h, w = self.latest.shape[:2]
        if self.proc is None and not self._open(h, w):
            self.finished = True
            return
        try:
            self.proc.stdin.write(self.latest.tobytes())
        except BrokenPipeError:
            self.finished = True
            return
        self.frames += 1
        if self.frames % int(self.fps * 10) == 0:
            self.get_logger().info(f"已写 {self.frames} 帧（{self.frames / self.fps:.1f}s）")
        if self.duration > 0 and (self.frames / self.fps) >= self.duration:
            self.finished = True

    def close(self) -> None:
        if self.proc is not None:
            try:
                self.proc.stdin.close()
            except Exception:
                pass
            self.proc.wait(timeout=30)
            self.get_logger().info(f"录制结束: {self.frames} 帧 / {self.frames / self.fps:.1f}s -> {self.out}")
            self.proc = None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/camera/image_raw")
    parser.add_argument("--out", required=True)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--duration", type=float, default=0.0)
    args = parser.parse_args()
    rclpy.init()
    node = RawRecorder(args.topic, args.out, args.fps, args.duration)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
