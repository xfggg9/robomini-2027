# vision · 发射架自瞄工作区

colcon 工作区，依赖仿真 submodule 的 `robomini_interfaces`（underlay）。

## 构建

```bash
source /opt/ros/jazzy/setup.bash
source /home/xfg/robomini-2027/sim/robomini_sim/ros2_ws/install/setup.bash   # underlay
cd /home/xfg/robomini-2027/vision && colcon build --symlink-install
source install/setup.bash
```

## 运行（一键：仿真 + 视觉）

```bash
ros2 launch robomini_vision_bringup demo.launch.py side:=blue
```

只起视觉节点（仿真已单独启动时）：

```bash
ros2 launch robomini_vision_bringup sim.launch.py side:=blue
```

## 包

| 包 | 职责 |
|---|---|
| `robomini_vision_interfaces` | `RuneDetection` / `AimStatus` 消息 |
| `robomini_vision` | 相机、检测、解算、弹道、预测、控制、火控节点 |
| `robomini_vision_bringup` | launch 与 YAML 配置（sim / real / eval） |

## 验收（对应中期考核）

| 项 | 命令 / 证据 |
|---|---|
| ② 相机实时显示 | `camera_node` 发布 `/vision/image_view` + 落盘 mp4 |
| ① 灯效识别标注 | `detector_node` 发布 `/vision/annotated` 与 `/vision/rune_detection` |
| ③ 位姿与转角 | `/vision/aim_status` 的 `target_position` / `err_yaw` / `err_pitch` |
| ④ 四阶段击打 | `tools/run_demo.sh` 一键跑四阶段，`tools/eval/eval_run.py` 出报告 |
