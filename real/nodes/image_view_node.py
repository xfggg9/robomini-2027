"""现实路径标注图显示节点（仅显示 ``/vision/annotated``，不参与检测/控制）。

用法::

    source tools/ros_env.sh
    tools/run_real.sh        # 会自动启动本显示节点

（本节点由 real/launch/real.launch.py 以脚本方式启动，不安装为 ros2 run 入口。）
"""

from __future__ import annotations

import os

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from robomini_vision.camera.camera_node import image_to_bgr

__all__ = ["ImageViewNode", "main"]


class ImageViewNode(Node):
    def __init__(self) -> None:
        super().__init__("image_view_node")
        self.declare_parameter("topic", "/vision/annotated")
        self.declare_parameter("window_name", "ROBOMINI annotated")
        self.declare_parameter("display", True)
        self.declare_parameter("stats_period", 1.0)
        self.topic = str(self.get_parameter("topic").value)
        self.window_name = str(self.get_parameter("window_name").value)
        self.display_requested = bool(self.get_parameter("display").value)
        self.stats_period = max(0.2, float(self.get_parameter("stats_period").value))
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, self.topic, self._on_image, qos)
        self._ok = False
        self._frames = 0
        self._last = 0.0
        self.create_timer(self.stats_period, self._on_stats)
        if self.display_requested and (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            try:
                cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
                cv2.resizeWindow(self.window_name, 960, 540)
                self._ok = True
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(f"无法创建标注窗口: {exc}")
        elif self.display_requested:
            self.get_logger().warning("display:=true 但 DISPLAY 未设置，标注窗口不打开（仍可远程看话题）")
        self.get_logger().info(f"image_view_node: topic={self.topic} display={self._ok}")

    def _on_image(self, msg: Image) -> None:
        self._frames += 1
        if not self._ok:
            return
        try:
            frame = image_to_bgr(msg)
            cv2.imshow(self.window_name, frame)
            cv2.waitKey(1)
        except Exception as exc:  # noqa: BLE001
            self._ok = False
            self.get_logger().warning(f"标注显示失败，已关闭窗口: {exc}")

    def _on_stats(self) -> None:
        self.get_logger().info(f"[annotated-view] frames={self._frames}")

    def close(self) -> None:
        if self._ok:
            try:
                cv2.destroyWindow(self.window_name)
            except Exception:  # noqa: BLE001
                pass


def main() -> None:
    rclpy.init()
    node = ImageViewNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
