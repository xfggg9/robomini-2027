#!/usr/bin/env python3
"""现实相机路径启动入口（OV9281 黑白，不启动仿真/云台/发射）。

启动内容
--------
1. ``real/nodes/real_camera_node.py``：读取外置 OV9281 UVC 相机，发布 JPEG 压缩流；
2. ``real/nodes/real_detector_node.py``：灰度灯条 + 5 靶板二维跟随，显示标注；
3. 不启动 aimer/云台/发射。

用法::

    ros2 launch real/launch/real.launch.py
    ros2 launch real/launch/real.launch.py \
        device:=/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0 \
        display:=true show_annotated:=true
"""

from __future__ import annotations

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _launch_setup(context, *args, **kwargs):  # noqa: ARG001
    real_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    config = LaunchConfiguration("config").perform(context).strip()
    if not config:
        config = os.path.join(real_root, "config", "real.yaml")
    device = LaunchConfiguration("device").perform(context).strip()
    display = _as_bool(LaunchConfiguration("display").perform(context))
    show_annotated = _as_bool(LaunchConfiguration("show_annotated").perform(context))

    camera_script = os.path.join(real_root, "nodes", "real_camera_node.py")
    detector_script = os.path.join(real_root, "nodes", "real_detector_node.py")

    camera_cmd = [
        sys.executable, camera_script,
        "--ros-args", "--params-file", config,
        "-p", f"device:={device}",
        "-p", f"display:={'true' if display else 'false'}",
    ]
    detector_cmd = [
        sys.executable, detector_script,
        "--ros-args", "--params-file", config,
        "-p", f"display:={'true' if show_annotated else 'false'}",
    ]
    nodes = [
        LogInfo(msg=(
            f"[real] 现实相机路径：device={device} display={display} "
            f"annotated_window={show_annotated}；不启动仿真/云台/发射"
        )),
        ExecuteProcess(cmd=camera_cmd, output="screen"),
        ExecuteProcess(cmd=detector_cmd, output="screen"),
    ]
    if show_annotated:
        nodes.append(LogInfo(msg="[real] 已启用检测标注窗口（由 detector_node 直接显示，可自行录屏）"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "device",
            default_value="/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0",
            description="外置 UVC 相机 capture 节点（默认稳定 by-id；也可用 CAMERA_DEVICE 覆盖）",
        ),
        DeclareLaunchArgument("config", default_value="",
                              description="real.yaml 路径（默认 real/config/real.yaml）"),
        DeclareLaunchArgument("display", default_value="true",
                              description="是否打开真实画面窗口"),
        DeclareLaunchArgument("show_annotated", default_value="true",
                              description="是否打开标注图窗口"),
        OpaqueFunction(function=_launch_setup),
    ])
