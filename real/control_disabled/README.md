# 云台 / 发射算法（暂不启动）

按需求，真实环境分支保留以下算法代码作为后续实车参考，但**不提供现实路径启动入口，也不会被 `real/launch/real.launch.py` 启动**：

- `vision/src/robomini_vision/robomini_vision/aimer_node.py`（云台/预测/弹道/火控主循环）
- `vision/src/robomini_vision/robomini_vision/controller/`（云台控制）
- `vision/src/robomini_vision/robomini_vision/ballistic/`（弹道）
- `vision/src/robomini_vision/robomini_vision/predictor/`（旋转预测）
- `vision/src/robomini_vision/robomini_vision/fire_control/`（火控）
- `vision/src/robomini_vision/robomini_vision/solver/`（位姿解算）

现实路径只启动：

```text
real/nodes/real_camera_node.py  →  real_detector_node.py（检测）
```

不启动 `aimer_node`，因此不会产生 `/vision_to_gimbal`，也不会开火。
如需在仿真中验证完整打靶，请切换到仿真入口 `tools/run_demo.sh`（仿真路径）。
