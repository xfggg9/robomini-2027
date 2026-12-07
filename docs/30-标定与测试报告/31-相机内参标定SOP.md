# 31 · 相机内参标定 SOP

> **目的**：确定相机内参 K（fx、fy、cx、cy）与畸变 D，保证像素 ↔ 三维换算正确。
> **关联编号**：`SIM-02`（仿真内参）、`SIM-08`（投影公式）、`TBD-SEN-02`（实车内参）、`TBD-SEN-13`（标定器材）、`I-19`（验收门限）。
> **适用**：仿真阶段核对 `SIM-02`；实车阶段标定 `TBD-SEN-02` 并生成 `camera_intrinsics.yaml`（`docs/20` §11（camera_intrinsics.yaml））。
> **元数据与记录模板**：见 [`README.md`](README.md) §2、§3。

## 1. 判定标准

| 项 | 判据 |
|---|---|
| 仿真 | `/camera/camera_info` 的 K / D 与 `SIM-02` 一致；用已知点投影复核残差在 `I-19` 内 |
| 实车 | 重投影 RMS 满足 `I-19`；标定文件 `status: calibrated`，来源指向本报告 |
| 失败处理 | 残差不达标时更换标定板角度 / 光照重新采集；仍不达标则报机械 / 电控检查镜头安装 |

## 2. 前置条件

- [ ] ROS 2 与仿真环境按 `SIM-01` 就绪；视觉工作区已构建
- [ ] 实车：相机驱动可出图；标定板（`TBD-SEN-13`）已检定并记录规格
- [ ] 标定文件目录 `vision/src/robomini_vision_bringup/config/calib/` 存在
- [ ] 已知当前 `side` 与 `docs/10` 参数版本

## 3. 仿真核对（约 5 分钟）

```bash
source tools/ros_env.sh
tools/run_sim.sh                       # 或 tools/run_demo.sh
ros2 topic echo /camera/camera_info --once
ros2 topic hz /camera/image_raw        # 频率对照 SIM-03
```

- 将输出中的 K（fx、fy、cx、cy）、分辨率、D 与 `SIM-02` 逐项比对；不一致时记录差异并核对 submodule commit（`SIM-01`）。
- 提交核对结论到本报告 §5 表格；不需要生成新标定文件。

## 4. 实车标定步骤

1. 打印 / 准备标定板（规格 `TBD-SEN-13`），确保平整、无强反光。
2. 启动相机（实车驱动或 `camera_node`），确认画面清晰、曝光固定（`TBD-SEN-04`）。
3. 运行 ROS 标定工具，参数用占位符替换为实际值：

```bash
source tools/ros_env.sh
ros2 run camera_calibration cameracalibrator \
  --size <棋盘内角点数> --square <方格边长m> \
  --ros-args -r image:=/camera/image_raw -r camera:=/camera
```

4. 采集样本：缓慢移动标定板，覆盖画面四角、中心与不同距离、不同倾角；样本数量以工具收敛为准并在记录表写明实际数量。
5. 在工具窗口依次执行 CALIBRATE、SAVE，得到标定结果与重投影误差。
6. 把结果转换为 `camera_intrinsics.yaml`（字段见 `docs/20` §11（camera_intrinsics.yaml）），填写 `source: docs/30/31`、日期与 `side`。
7. 用已知尺寸物体复核：固定距离拍摄已知边长目标，按投影公式反算距离，偏差记录到记录表。

## 5. 记录表（追加行）

| 日期 | commit | 环境 | 相机 / 镜头 | 分辨率 | 标定板 | 样本数 | fx | fy | cx | cy | D | 重投影 RMS | 结论 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
|  |  |  |  |  |  |  |  |  |  |  |  |  |  |

- 仿真核对单独一行：环境填「仿真」，备注 `SIM-02` 与实测差异。
- 所有列的单位：像素；D 按 OpenCV 顺序记录。

## 6. 回填与提交

1. 更新 `docs/10`：实车值回填 `TBD-SEN-02`（状态改 `✅`），仿真差异若涉及 `SIM-02` 需确认 submodule 版本。
2. 更新 `camera_intrinsics.yaml` 并本地验证加载：启动 `detector_node` / `aimer_node` 无参数告警。
3. 单独提交 `params: TBD-SEN-02 相机内参标定`，PR 附本报告链接与重投影误差截图。
4. 重跑 `docs/00` §5.2 中 R-05（位姿精度）与 R-11（红蓝切换）。

## 7. 常见问题

| 现象 | 处理 |
|---|---|
| 无图像 | 检查仿真是否启动、`side` 是否正确、话题是否 `/camera/image_raw` |
| 标定板检测不到 | 降低反光、增加对比度；确认内角点数与工具参数一致 |
| 畸变系数异常大 | 检查样本是否覆盖画面边缘；镜头是否为广角 / 鱼眼（模型需换） |
| 仿真与实车内参差异大 | 正常现象：`SIM-02` 是仿真默认值，实车必须重标；两者不可混用 |
| 标定后位姿误差变大 | 检查 `side`、分辨率、D 顺序；回退上一版标定文件并复核 |

## 8. 关联文档与参考

- 仿真内参来源：`docs/10` `SIM-02`；submodule 版本 `SIM-01`；实车参数 `TBD-SEN-02`。
- 投影公式与相机安装：`docs/10` `SIM-05`、`SIM-08`。
- 标定文件格式：`docs/20` §11（camera_intrinsics.yaml）；标定记录模板：`docs/30/README.md` §2–§3。
- 验收门限：`docs/10` `I-19`；回归项：`docs/00` §5.2 的 R-05、R-11。
