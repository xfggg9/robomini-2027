#!/usr/bin/env python3
"""把任意 sensor_msgs/Image 话题录成**实时** mp4（用于第①/②题证据视频）。

与 camera_node 的 `record_mp4` 区别：可录任意图像话题（如 `/vision/annotated`、
`/vision/demo_view`）。采用固定时钟写帧：按 `fps` 定时写"最新一帧"，没有新帧时
重复上一帧，因此**视频时长等于真实录制时长**（不会因话题掉帧而变成快放）。

用法（先 source tools/ros_env.sh）::

    python3 tools/record_topic_video.py --topic /vision/annotated \
        --out submission/videos/03_实时标注.mp4 --fps 10 --duration 60

参数：
    --topic     图像话题（sensor_msgs/Image，支持 rgb8/bgr8/mono8）
    --out       输出 mp4 路径（目录自动创建）
    --fps       固定录制帧率（默认 10）
    --duration  录制时长 s（0 表示直到 Ctrl-C，默认 0）
    --scale     缩放比例（默认 1.0，可 0.5 减小体积）
    --timeout   首帧超时 s（默认 20，超时退出）
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

_ENCODINGS = {
    "rgb8": (3, cv2.COLOR_RGB2BGR),
    "bgr8": (3, None),
    "rgba8": (4, cv2.COLOR_RGBA2BGR),
    "bgra8": (4, cv2.COLOR_BGRA2BGR),
    "mono8": (1, cv2.COLOR_GRAY2BGR),
}


class TopicRecorder(Node):
    def __init__(self, topic: str, out: str, fps: float, duration: float, scale: float) -> None:
        super().__init__("record_topic_video")
        self.out = out
        self.fps = max(1.0, fps)
        self.duration = max(0.0, duration)
        self.scale = max(0.1, min(1.0, scale))
        self.writer = None
        self.frames = 0
        self.latest = None
        self.start_wall = time.time()
        self.finished = False
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, topic, self._on_image, qos)
        self.create_timer(1.0 / self.fps, self._tick)
        self.get_logger().info(
            f"recorder 启动: topic={topic} out={out} fps={self.fps:.1f} duration={self.duration:.0f}s"
        )

    def _on_image(self, msg: Image) -> None:
        enc = (msg.encoding or "bgr8").lower()
        if enc not in _ENCODINGS:
            return
        channels, conv = _ENCODINGS[enc]
        buf = np.frombuffer(bytes(msg.data), np.uint8)
        expected = int(msg.height) * int(msg.width) * channels
        if buf.size < expected:
            return
        img = buf[:expected].reshape(int(msg.height), int(msg.width), channels)
        if channels == 1:
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        elif conv is not None:
            img = cv2.cvtColor(img, conv)
        if self.scale != 1.0:
            img = cv2.resize(img, None, fx=self.scale, fy=self.scale)
        self.latest = img

    def _open(self, width: int, height: int) -> bool:
        os.makedirs(os.path.dirname(os.path.abspath(self.out)) or ".", exist_ok=True)
        self.writer = cv2.VideoWriter(self.out, cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (width, height))
        if not self.writer.isOpened():
            self.get_logger().error(f"无法创建视频文件 {self.out}")
            return False
        self.get_logger().info(f"开始录制: {width}x{height}@{self.fps:.1f}fps -> {self.out}")
        return True

    def _tick(self) -> None:
        if self.latest is None:
            if time.time() - self.start_wall > 20.0:
                self.get_logger().error("20 s 内未收到图像帧，退出")
                self.finished = True
            return
        if self.writer is None and not self._open(self.latest.shape[1], self.latest.shape[0]):
            self.finished = True
            return
        self.writer.write(self.latest)
        self.frames += 1
        if self.frames % int(self.fps * 10) == 0:
            self.get_logger().info(f"已写 {self.frames} 帧（{self.frames / self.fps:.1f}s）")
        if self.duration > 0 and (self.frames / self.fps) >= self.duration:
            self.finished = True

    def close(self) -> None:
        if self.writer is not None:
            self.writer.release()
            self.get_logger().info(f"录制结束: {self.frames} 帧 / {self.frames / self.fps:.1f}s -> {self.out}")
            self.writer = None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/vision/annotated")
    parser.add_argument("--out", required=True)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--scale", type=float, default=1.0)
    args = parser.parse_args()

    rclpy.init()
    node = TopicRecorder(args.topic, args.out, args.fps, args.duration, args.scale)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.02)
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
