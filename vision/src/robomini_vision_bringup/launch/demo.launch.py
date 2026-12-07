"""一键启动：robomini_sim 仿真 + 视觉三节点（中期考核演示入口）。

    ros2 launch robomini_vision_bringup demo.launch.py
    ros2 launch robomini_vision_bringup demo.launch.py side:=red ammo_quota:=100
    ros2 launch robomini_vision_bringup demo.launch.py gui:=true

前置：已 source `/opt/ros/jazzy/setup.bash` 与
`sim/robomini_sim/ros2_ws/install/setup.bash`，并 `colcon build` 过 vision 工作区。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_share = get_package_share_directory("robomini_sim")
    vision_share = get_package_share_directory("robomini_vision_bringup")

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, "launch", "sim.launch.py")),
        launch_arguments={
            "side": LaunchConfiguration("side"),
            "gui": LaunchConfiguration("gui"),
            "control_mode": LaunchConfiguration("control_mode"),
            "ammo_mode": LaunchConfiguration("ammo_mode"),
            "ammo_quota": LaunchConfiguration("ammo_quota"),
            "auto_advance": LaunchConfiguration("auto_advance"),
            "render_backend": LaunchConfiguration("render_backend"),
            "partition": LaunchConfiguration("partition"),
            "fire_speed": LaunchConfiguration("fire_speed"),
        }.items(),
    )

    vision_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(vision_share, "launch", "sim.launch.py")),
        launch_arguments={
            "side": LaunchConfiguration("side"),
            "config": LaunchConfiguration("vision_config"),
            "annotated_dir": LaunchConfiguration("annotated_dir"),
            "annotated_save_rate": LaunchConfiguration("annotated_save_rate"),
            "record_mp4": LaunchConfiguration("record_mp4"),
            "record_dir": LaunchConfiguration("record_dir"),
            "annotate_mode": LaunchConfiguration("annotate_mode"),
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("side", default_value="blue"),
            DeclareLaunchArgument("gui", default_value="false"),
            DeclareLaunchArgument("control_mode", default_value="auto"),
            DeclareLaunchArgument("ammo_mode", default_value="counting"),
            DeclareLaunchArgument("ammo_quota", default_value="100"),
            DeclareLaunchArgument("auto_advance", default_value="true"),
            DeclareLaunchArgument("render_backend", default_value="auto"),
            DeclareLaunchArgument("partition", default_value="rb27_demo"),
            DeclareLaunchArgument("fire_speed", default_value="12.0"),
            DeclareLaunchArgument("vision_config", default_value="", description="视觉参数 YAML（默认 sim.yaml）"),
            DeclareLaunchArgument("annotated_dir", default_value="", description="标注图落盘目录（第①题证据）"),
            DeclareLaunchArgument("annotated_save_rate", default_value="5.0"),
            DeclareLaunchArgument("record_mp4", default_value="false", description="原始画面录像（第②题证据）"),
            DeclareLaunchArgument("record_dir", default_value="evidence"),
            DeclareLaunchArgument("annotate_mode", default_value="full",
                                  description="full=调试标注；lights=仅灯效标注（交付视频）"),
            LogInfo(msg="[robomini] 启动仿真 + 视觉（中期考核）"),
            sim_launch,
            vision_launch,
        ]
    )
