# ROBOMINI 2027 · 机甲杯校队仓库

华南理工大学「机甲杯」校级比赛队伍仓库，覆盖机械 / 电控 / 算法三方向。
本期（2026-11-19 ~ 2026-12-20）算法组交付**仿真自动打靶 + 现实相机路径（②）**；`real` 分支另外包含 OV9281 黑白视觉与 **STM32F407 麦轮手动底盘**（PWM/编码器/速度 PI/UART 遥控/松手停车）。机械臂、实车云台/发射仍属后续工作。

> 中期仿真代码在 **`midterm` 分支**；现实环境算法与麦轮底盘在 **`real` 分支**（目录 `real/`；视觉只做真实相机+检测，底层见 `real/stm32f407/`，不启动云台/发射）。`main` 保留初始实车基线。

- 赛项背景、规则约束与模块规格： [`docs/00-算法组任务书.md`](docs/00-算法组任务书.md)
- 全部数值（尺寸 / 阈值 / 频率 / 评分）： [`docs/10-参数总表.md`](docs/10-参数总表.md)
- 话题 / 消息 / 开火语义 / 真值隔离： [`docs/20-接口协议.md`](docs/20-接口协议.md)
- 提交材料与证据清单： [`docs/40-中期考核提交清单.md`](docs/40-中期考核提交清单.md)
- 双路径运行（现实相机 / 仿真）： [`docs/46-双路径运行说明.md`](docs/46-双路径运行说明.md)
- 下位机历史说明： [`docs/45-下位机算法暂缓说明.md`](docs/45-下位机算法暂缓说明.md)（当前麦轮实现见 `real/stm32f407/`）
- 分支 / 提交 / 评审规范： [`docs/41-开发与评审规范.md`](docs/41-开发与评审规范.md)

## Quickstart

前置：Ubuntu 24.04 LTS + ROS 2 Jazzy + Gazebo Harmonic（版本组合见 `docs/10` 的 `SIM-01`）。
首次拉取必须带 `--recursive`（仿真为 submodule）。

```bash
# 1) 拉取（含仿真 submodule）
git clone --recursive https://github.com/xfggg9/robomini-2027.git
cd robomini-2027

# 2) 检查环境（打印各组件版本）
tools/setup_env.sh

# 3) 构建仿真（首次或升级 submodule 后）
export TMPDIR=/var/tmp          # /tmp 空间不足时必需
cd sim/robomini_sim && bash scripts/build.sh && cd ../..

# 4) 构建视觉工作区（自动加载仿真 underlay）
tools/build_all.sh

# 5a) 现实相机 ②：真实画面 + 检测（不启动仿真/云台/发射）
tools/run_real.sh                         # 默认 /dev/video2；可用 CAMERA_DEVICE 覆盖

# 5b) 仿真 ①③④：一键仿真 + 视觉三节点 + 录制证据（Ctrl-C 结束）
tools/run_demo.sh

# 6) 只启动仿真 / 只启动视觉（两个终端）
tools/run_sim.sh                       # 终端 A
tools/run_algo.sh                      # 终端 B（先 source tools/ros_env.sh）
```

常用环境变量（脚本有默认值；多实例并行时 `SIM_PARTITION` 必须唯一）：`SIM_SIDE`（`blue`/`red`）、`SIM_PARTITION`（Gazebo 实例隔离名）、`AMMO_QUOTA`（发弹额度，评测口径见 `docs/10` `I-04`）、`RECORD`（`1` 录制证据 / `0` 不录制）。

评测与录包：

```bash
tools/record_bag.sh run_20261201_fixed_blue        # 录包 → evidence/bags/
python3 tools/eval/eval_run.py --duration <秒数> --out evidence/eval/<名称>
```

## 目录结构

```text
├── docs/                # 单一事实源：任务书 / 参数表 / 接口 / 标定报告 / 提交清单 / 开发规范
├── vision/src/          # 上位机 colcon 工作区（本期主力）
│   ├── robomini_vision_interfaces/   # RuneDetection / AimStatus
│   ├── robomini_vision/              # 节点与算法模块（camera/detector/solver/...）
│   └── robomini_vision_bringup/      # launch 与 config/sim.yaml
├── real/                # OV9281 视觉 + 麦轮 Python 算法 + STM32F407 工程/固件
├── firmware/            # 仅历史说明；真实底盘工程在 real/stm32f407/
├── sim/                 # robomini_sim submodule + 部署说明
├── tools/               # setup_env / build_all / run_sim / run_algo / run_demo / run_real / record / eval
├── tests/ datasets/     # 单测 / 仿真在环用例；Git LFS 样本与录包
├── evidence/            # 本地产出：录包 / 截图 / 视频（不入库）
└── robomini-2027.code-workspace
```

## 里程碑

| 阶段 | 日期 | 目标 |
|---|---|---|
| S0 | 11-20 ~ 11-22 | 仓库、文档 v0.2、参数与接口冻结 |
| S1–S3 | 11-23 ~ 12-05 | ② 相机显示 → ① 灯效识别标注 → ③ 位姿与枪管转角 |
| S4–S7 | 12-06 ~ 12-17 | ④ 固定靶 → 随机固定靶 → 小能量机关 → 大能量机关 |
| S8 | 12-18 ~ 12-19 | 冻结、打 tag、材料自检（`midterm` 不合并 `main`） |
| 中期提交 | 2026-12-20 23:59 | 组长统一提交（`docs/40`） |

详细计划、回归用例与风险见 [`docs/00`](docs/00-算法组任务书.md) §5。

## 分支与提交

| 项 | 约定 |
|---|---|
| 稳定分支 | `main`：初始基线；当前现实/底盘在 `real` |
| 仿真分支 | `midterm`：仿真环境特供（依赖 `robomini_sim`），**不合并 `main`** |
| 现实分支 | `real`：OV9281 视觉、麦轮底盘与 STM32 固件；本轮修改均在此分支 |
| 功能分支 | `feat/<模块>-<简述>`，从 `midterm` 切出，PR 合回 |
| 提交规范 | Conventional Commits（`feat:` / `fix:` / `params:` / `docs:` / `test:` …） |
| 参数变更 | 单独 `params: <编号> <摘要>`，先改 `docs/10` 再改配置 |
| 评审 | 至少 1 人；接口 / 参数 / 坐标系变更需算法 + 电控会签 |

完整流程见 [`docs/41-开发与评审规范.md`](docs/41-开发与评审规范.md)。

## 验收命令

```bash
source tools/ros_env.sh

# 仿真基础（E3）
ros2 topic hz /camera/image_raw              # 频率对照 docs/10 SIM-03
ros2 topic echo /camera/camera_info --once   # 内参对照 SIM-02

# 视觉链路（E5–E8）
ros2 topic hz /vision/image_view
ros2 topic hz /vision/rune_detection
ros2 topic echo /vision/aim_status --once
ros2 topic hz /vision_to_gimbal

# 测试
cd vision && colcon test --packages-select robomini_vision && colcon test-result --verbose
python3 -m pytest tests/unit -q

# 真值隔离（E9，完整命令见 docs/20 §6）
grep -rn "rune/state" vision/src/robomini_vision --include='*.py' --include='*.yaml'
```

## 文档导航

| 文档 | 内容 |
|---|---|
| [`docs/00`](docs/00-算法组任务书.md) | 范围、架构、模块规格、排期、回归与风险 |
| [`docs/10`](docs/10-参数总表.md) | `FLD` / `REG` / `SIM` / `H` / `I` 与 `TBD` 分组 |
| [`docs/20`](docs/20-接口协议.md) | 节点、话题、QoS、消息、开火语义、串口帧、标定文件 |
| [`docs/30`](docs/30-标定与测试报告/README.md) | 标定与测试 SOP、四阶段记录 |
| [`docs/40`](docs/40-中期考核提交清单.md) | 材料、证据、视频分镜、DoD |
| [`docs/41`](docs/41-开发与评审规范.md) | 分支、提交、PR、代码风格 |

## 常见问题

| 现象 | 处理 |
|---|---|
| `colcon` / `ros2` 找不到 | 先 `source /opt/ros/jazzy/setup.bash`，再 `source tools/ros_env.sh`；顺序不能反 |
| 仿真构建失败、`/tmp` 空间不足 | `export TMPDIR=/var/tmp` 后重试（`sim/部署说明.md`） |
| 多实例数据串台 | `SIM_PARTITION` 必须唯一；必要时同时设置 `ROS_DOMAIN_ID` |
| 相机不出图 / 云台不响应 | 确认仿真已启动、`side` 正确；指令需持续发布且间隔小于 `SIM-10` 超时 |
| 画面显示但不开火 | 检查 `enable_fire`、pending 唯一性、瞄准容差 `H-13`、额度与冷却 |
| `git clone` 后 `sim/` 为空 / 大文件失败 | 使用 `--recursive` 或 `git submodule update --init --recursive`；大文件走 Git LFS，`evidence/` 不入库 |

## 环境基线

| 项 | 说明 |
|---|---|
| OS / ROS 2 / Gazebo / submodule | 版本与锁定 commit 见 `docs/10` `SIM-01`，全员保持一致；`git submodule status` 可核对 |
| 渲染 / Python | 优先 GPU（headless EGL），无 GPU 回退 CPU；使用系统 Python 3 与 ROS 2 Jazzy 绑定 |

## License

本仓库代码以 MIT 许可发布；规则手册与比赛资料版权归赛事主办方 / 华南虎机器人实验室所有。
