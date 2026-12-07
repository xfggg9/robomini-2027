"""启动视觉三节点（仿真已单独启动时使用）。

    ros2 launch robomini_vision_bringup sim.launch.py
    ros2 launch robomini_vision_bringup sim.launch.py side:=red use_sim_time:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ("1", "true", "yes", "on")


def _launch_setup(context, *args, **kwargs):  # noqa: ARG001
    side = LaunchConfiguration("side").perform(context).strip()
    config = LaunchConfiguration("config").perform(context).strip()
    annotated_dir = LaunchConfiguration("annotated_dir").perform(context).strip()
    annotated_save_rate = float(LaunchConfiguration("annotated_save_rate").perform(context))
    record_mp4 = LaunchConfiguration("record_mp4").perform(context).strip().lower() in ("1", "true", "yes", "on")
    record_dir = LaunchConfiguration("record_dir").perform(context).strip()
    annotate_mode = LaunchConfiguration("annotate_mode").perform(context).strip()
    enable_aimer = LaunchConfiguration("enable_aimer").perform(context).strip().lower() in ("1", "true", "yes", "on")
    if not config:
        config = os.path.join(get_package_share_directory("robomini_vision_bringup"), "config", "sim.yaml")
    log = [LogInfo(msg=f"[vision] side={side} config={config} annotated_dir={annotated_dir!r} record_mp4={record_mp4} record_dir={record_dir!r}")]
    nodes = [
        Node(
            package="robomini_vision",
            executable="camera_node",
            name="camera_node",
            output="screen",
            parameters=[config, {"side": side, "use_sim_time": True, "record_mp4": record_mp4, "record_dir": record_dir}],
        ),
        Node(
            package="robomini_vision",
            executable="detector_node",
            name="detector_node",
            output="screen",
            parameters=[config, {"side": side, "use_sim_time": True,
                                 "annotated_dir": annotated_dir,
                                 "annotated_save_rate": annotated_save_rate,
                                 "annotate_mode": annotate_mode}],
        ),
    ]
    if enable_aimer:
        nodes.append(Node(
            package="robomini_vision",
            executable="aimer_node",
            name="aimer_node",
            output="screen",
            parameters=[config, {"side": side, "use_sim_time": True}],
        ))
    return log + nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("side", default_value="blue", description="blue / red"),
            DeclareLaunchArgument("config", default_value="", description="参数 YAML（默认 sim.yaml）"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("annotated_dir", default_value="",
                                  description="标注图落盘目录（空=不落盘，用于录制第①题证据）"),
            DeclareLaunchArgument("annotated_save_rate", default_value="5.0"),
            DeclareLaunchArgument("annotate_mode", default_value="full",
                                  description="full=调试全量标注；lights=仅灯效标注（交付视频）"),
            DeclareLaunchArgument("record_mp4", default_value="false"),
            DeclareLaunchArgument("record_dir", default_value="evidence"),
            DeclareLaunchArgument("enable_aimer", default_value="true",
                                  description="是否启动 aimer（云台/发射）；证据采集可设 false 只跑相机+检测"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
