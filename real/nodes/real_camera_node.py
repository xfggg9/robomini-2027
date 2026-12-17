"""现实相机采集节点（真实环境路径，不启动仿真、不启动云台/发射）。

职责
----
* 用 OpenCV ``VideoCapture`` 打开外置 OV9281 UVC 相机（默认按稳定 by-id：LRCP V720P，型号 LRCP720P_OV9281）；
* 按配置分辨率/帧率采集，发布：

  - ``/camera/image_raw``（``sensor_msgs/Image``，bgr8，wall-clock 时间戳）
  - ``/camera/camera_info``（``sensor_msgs/CameraInfo``，未标定时为近似内参）
  - ``/vision/image_view``（原始画面，供显示/外部工具）

* ``display:=true`` 时打开真实画面窗口；**窗口不叠加任何文字/标注**；
* 只负责“读取 + 显示”，不做检测、不做云台/发射控制。

运行（仓库根目录）::

    source tools/ros_env.sh
    tools/run_real.sh

（本节点由 real/launch/real.launch.py 以脚本方式启动，不安装为 ros2 run 入口。）
"""

from __future__ import annotations

import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

__all__ = ["RealCameraNode", "main"]


def _sensor_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=int(depth),
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT,
    )


class RealCameraNode(Node):
    def __init__(self) -> None:
        super().__init__("real_camera_node")

        # LRCP V720P 的稳定 by-id；不要依赖 /dev/videoN（可能被内置相机占用）。
        self.declare_parameter(
            "device",
            "/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0",
        )
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("fourcc", "MJPG")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("info_topic", "/camera/camera_info")
        self.declare_parameter("view_topic", "/vision/image_view")
        self.declare_parameter("display", True)
        self.declare_parameter("publish_view", True)  # 是否额外发布 /vision/image_view（通常关掉以降低带宽）
        self.declare_parameter("publish_raw", True)  # 是否发布未压缩 /camera/image_raw（1280×720 高带宽，现实路径默认关）
        self.declare_parameter("publish_compressed", False)  # 是否发布 JPEG 压缩流（现实路径默认开，检测用）
        self.declare_parameter("compressed_topic", "/camera/image_raw/compressed")
        self.declare_parameter("jpeg_quality", 80)
        self.declare_parameter("window_name", "ROBOMINI real camera")
        self.declare_parameter("stats_period", 1.0)
        self.declare_parameter("hfov_deg", 60.0)
        self.declare_parameter("frame_id", "real_camera")
        self.declare_parameter("buffer_size", 1)

        self.device = str(self.get_parameter("device").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = max(1.0, float(self.get_parameter("fps").value))
        self.fourcc = str(self.get_parameter("fourcc").value).strip()
        self.window_name = str(self.get_parameter("window_name").value)
        self.stats_period = max(0.2, float(self.get_parameter("stats_period").value))
        self.hfov_deg = float(self.get_parameter("hfov_deg").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.buffer_size = max(1, int(self.get_parameter("buffer_size").value))
        self.display_requested = bool(self.get_parameter("display").value)
        self.publish_view = bool(self.get_parameter("publish_view").value)
        self.publish_raw = bool(self.get_parameter("publish_raw").value)
        self.publish_compressed = bool(self.get_parameter("publish_compressed").value)
        self.jpeg_quality = int(self.get_parameter("jpeg_quality").value)

        # 近似内参：真实相机未标定时用于 CameraInfo 占位；检测算法不依赖它（除非后续接几何）。
        fx = self.width / (2.0 * math.tan(math.radians(max(20.0, self.hfov_deg)) / 2.0))
        fy = fx
        cx = self.width / 2.0
        cy = self.height / 2.0
        k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]

        qos = _sensor_qos(1)
        self.pub_image = self.create_publisher(Image, str(self.get_parameter("image_topic").value), qos)
        self.pub_info = self.create_publisher(CameraInfo, str(self.get_parameter("info_topic").value), qos)
        self.pub_view = self.create_publisher(Image, str(self.get_parameter("view_topic").value), qos)
        self.pub_compressed = None
        if self.publish_compressed:
            self.pub_compressed = self.create_publisher(
                CompressedImage, str(self.get_parameter("compressed_topic").value), qos)

        self._display_ok = False
        self._show_error_logged = False
        self._has_display_env = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        if self.display_requested:
            self._init_display()

        self._cap: cv2.VideoCapture | None = None
        self._open_camera()
        self._read_fail = 0
        self._frames = 0
        self._stat_t0 = time.time()
        self._stat_frames = 0
        self._info_logged = False

        self.create_timer(1.0 / self.fps, self._tick)
        self.create_timer(self.stats_period, self._on_stats)
        self.get_logger().info(
            f"real_camera_node 启动: device={self.device!r} {self.width}x{self.height}@{self.fps:.0f} "
            f"fourcc={self.fourcc!r} display={'try' if self.display_requested else 'off'} "
            f"raw={self.publish_raw} compressed={self.publish_compressed} view={self.publish_view}"
        )

    # ------------------------------------------------------------------ 相机
    def _open_camera(self) -> None:
        dev = self.device
        if dev.isdigit():
            dev = int(dev)
        for backend, name in ((cv2.CAP_V4L2, "V4L2"), (cv2.CAP_ANY, "ANY")):
            cap = cv2.VideoCapture(dev, backend)
            if not cap.isOpened():
                cap.release()
                continue
            if self.fourcc:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc[:4]))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
            cap.set(cv2.CAP_PROP_FPS, float(self.fps))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, float(self.buffer_size))
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                continue
            self._cap = cap
            h, w = frame.shape[:2]
            self.width, self.height = int(w), int(h)
            real_fps = float(cap.get(cv2.CAP_PROP_FPS)) or self.fps
            self.get_logger().info(
                f"已打开现实相机（{name}）: {self.width}x{self.height}@{real_fps:.1f}fps，已读到首帧"
            )
            return
        self.get_logger().error(
            f"无法打开现实相机 {self.device!r}；请检查设备是否存在、当前用户是否在 video 组、"
            "以及是否被其他程序占用。可用 python3 -c 'import cv2; print(cv2.VideoCapture(0).isOpened())' 先排查。"
        )

    # ------------------------------------------------------------------ 显示
    def _init_display(self) -> None:
        if not self._has_display_env:
            self.get_logger().warning("display:=true 但 DISPLAY/WAYLAND_DISPLAY 未设置，跳过真实画面窗口")
            return
        try:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            cv2.resizeWindow(self.window_name, 960, 540)
            self._display_ok = True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"无法创建真实画面窗口，跳过显示: {exc}")

    def _show(self, frame: np.ndarray) -> None:
        try:
            cv2.imshow(self.window_name, frame)  # 纯原始画面，不叠加任何文字
            cv2.waitKey(1)
        except Exception as exc:  # noqa: BLE001
            self._display_ok = False
            if not self._show_error_logged:
                self._show_error_logged = True
                self.get_logger().warning(f"真实画面显示失败，已关闭窗口: {exc}")

    # ------------------------------------------------------------------ 发布
    @staticmethod
    def _bgr_to_msg(frame: np.ndarray, stamp, frame_id: str) -> Image:
        h, w = frame.shape[:2]
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height = int(h)
        msg.width = int(w)
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = int(w) * 3
        msg.data = frame.tobytes()
        return msg

    def _tick(self) -> None:
        if self._cap is None:
            return
        ok, frame = self._cap.read()
        if not ok or frame is None:
            self._read_fail += 1
            if self._read_fail % max(1, int(self.fps)) == 0:
                self.get_logger().warning(
                    f"现实相机读帧失败（累计 {self._read_fail} 次），检查 USB/设备占用/权限"
                )
            return
        stamp = self.get_clock().now().to_msg()
        img = self._bgr_to_msg(frame, stamp, self.frame_id)
        info = CameraInfo()
        info.header = img.header
        info.height = img.height
        info.width = img.width
        info.distortion_model = "plumb_bob"
        info.d = []
        fx = self.width / (2.0 * math.tan(math.radians(max(20.0, self.hfov_deg)) / 2.0))
        info.k = [fx, 0.0, self.width / 2.0, 0.0, fx, self.height / 2.0, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, self.width / 2.0, 0.0, 0.0, fx, self.height / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        if self.publish_raw:
            self.pub_image.publish(img)
        if self.publish_view:
            self.pub_view.publish(img)
        if self.publish_compressed and self.pub_compressed is not None:
            ok, enc = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if ok:
                cmsg = CompressedImage()
                cmsg.header = img.header
                cmsg.format = "jpeg"
                cmsg.data = enc.tobytes()
                self.pub_compressed.publish(cmsg)
        self.pub_info.publish(info)
        self._frames += 1
        self._stat_frames += 1
        if self.display_requested and self._display_ok:
            self._show(frame)
        if not self._info_logged:
            self._info_logged = True
            self.get_logger().info(
                f"已发布真实相机画面: {img.width}x{img.height} bgr8，frame_id={self.frame_id!r}；"
                "检测节点与标注显示见 real/README.md"
            )

    def _on_stats(self) -> None:
        now = time.time()
        dt = max(1e-6, now - self._stat_t0)
        fps = self._stat_frames / dt
        self._stat_t0 = now
        self._stat_frames = 0
        if self._cap is not None:
            self.get_logger().info(
                f"[real-camera] {self.width}x{self.height} fps={fps:.1f}/{self.fps:.0f} "
                f"frames={self._frames} read_fail={self._read_fail}"
            )

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        if self._display_ok:
            try:
                cv2.destroyWindow(self.window_name)
            except Exception:  # noqa: BLE001
                pass


def main() -> None:
    rclpy.init()
    node = RealCameraNode()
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
