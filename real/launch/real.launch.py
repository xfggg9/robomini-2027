#!/usr/bin/env python3
"""现实相机路径启动入口（真实环境算法，不启动仿真/云台/发射）。

启动内容
--------
1. ``real/nodes/real_camera_node.py``：读取电脑摄像头，发布真实画面（JPEG 压缩）；
2. ``real/nodes/real_detector_node.py``：二维跟随（方案 A），检测圆盘中心/尺度/相位并绘制 5 槽位标注，不依赖真实靶/云台参数；
3. 不启动 aimer/云台/发射。

**不会启动**：Gazebo、仿真相机、aimer_node、云台/舵机/发射/弹道/火控。

用法::

    ros2 launch real/launch/real.launch.py
    ros2 launch real/launch/real.launch.py device:=/dev/video0 display:=true show_annotated:=true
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
    side = LaunchConfiguration("side").perform(context).strip()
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
    nodes = [
        LogInfo(msg=(
            f"[real] 现实相机路径：device={device} side={side} display={display} "
            f"annotated_window={show_annotated}；不启动仿真/云台/发射"
        )),
        ExecuteProcess(cmd=camera_cmd, output="screen"),
        ExecuteProcess(
            cmd=[sys.executable, detector_script, "--ros-args", "--params-file", config,
                 "-p", f"side:={side}", "-p", f"display:={'true' if show_annotated else 'false'}"],
            output="screen",
        ),
    ]
    if show_annotated:
        nodes.append(LogInfo(msg="[real] 已启用检测标注窗口（由 detector_node 直接显示，可自行录屏）"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("device", default_value="/dev/video0", description="摄像头设备，如 /dev/video0"),
        DeclareLaunchArgument("side", default_value="blue", description="识别颜色阵营 blue/red"),
        DeclareLaunchArgument("config", default_value="", description="real.yaml 路径（默认 real/config/real.yaml）"),
        DeclareLaunchArgument("display", default_value="true", description="是否打开真实画面窗口"),
        DeclareLaunchArgument("show_annotated", default_value="true", description="是否打开标注图窗口"),
        OpaqueFunction(function=_launch_setup),
    ])
