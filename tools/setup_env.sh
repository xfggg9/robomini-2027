#!/usr/bin/env bash
# 检查并打印运行环境版本（中期考核基线：Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic）。
set -e
echo "[env] ubuntu : $(lsb_release -ds 2>/dev/null || cat /etc/os-release | grep PRETTY_NAME)"
echo "[env] ros2   : $(source /opt/ros/jazzy/setup.bash 2>/dev/null && ros2 --version 2>/dev/null | head -1)"
echo "[env] gazebo : $(gz sim --version 2>/dev/null | head -1)"
echo "[env] cmake  : $(cmake --version | head -1)"
echo "[env] g++    : $(g++ --version | head -1)"
echo "[env] python : $(python3 --version)"
echo "[env] numpy  : $(python3 -c 'import numpy;print(numpy.__version__)' 2>/dev/null)"
echo "[env] opencv : $(python3 -c 'import cv2;print(cv2.__version__)' 2>/dev/null)"
echo "[env] colcon : $(which colcon || echo MISSING)"
echo "[env] sim    : $(test -d sim/robomini_sim/ros2_ws/install && echo '已构建' || echo '未构建，先跑 sim/robomini_sim/scripts/build.sh')"
