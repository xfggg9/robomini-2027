# ROBOMINI 2027 · 华南理工大学“机甲杯”参赛项目

本仓库是华南理工大学 2027 年“机甲杯”机器人对抗赛的参赛工程，覆盖算法方向的四道中期考核题，并保留现实相机路径、手动麦轮底盘和 STM32F407 固件的实现。

**评审请直接看这三份材料：**

| 材料 | 用途 |
|---|---|
| [技术文档](submission/技术文档.md) / [PDF](submission/技术文档.pdf) | 六段式技术说明：创新点、功能介绍、效果演示、项目结构、算法原理、优化方向 |
| [使用说明-考官版](submission/使用说明-考官版.md) / [PDF](submission/使用说明-考官版.pdf) | 按场景的最短操作步骤、预期现象和排查 |
| [仓库访问说明](submission/仓库访问说明.md) | 仓库地址、分支、离线提交包 |

## 当前交付

- **仿真自动打靶（考核 ①③④）**：相机图像 → 灯效识别 → 单目靶面求交 → 预测 → 弹道 → 云台控制 → 单发火控；在 Gazebo 中完成固定靶、随机固定靶、小能量机关、大能量机关。
- **现实相机（考核 ②）**：打开外置 OV9281 黑白 UVC 相机，显示真实画面和 5 靶二维跟随标注；不启动自瞄、云台和发射。
- **手动麦轮底盘**：Python 麦轮运动学/里程计内核，以及 STM32F407 四轮独立 PWM、编码器、速度 PI、USART2 遥控和 100 ms 失联短路制动工程。底盘为手动操作，不属于算法四题。

### 结果摘要（2026-12-17，蓝方，仿真）

- 复位后 100 秒：**3300 分**、发弹 **65 发**、计分命中 **64 个**、**12 次**阶段/轮完成、扣分 **0**。
- 分模式：固定靶 5、随机固定靶 5、小能量机关 29、大能量机关 25 个计分命中；小符完成 5 轮，大符完成 5 轮。
- 大符参数补充测试：四组 `a/ω` 角点均完成 5 靶，总发弹 21、命中 20。
- 单元测试：视觉算法 **34 项**通过，现实相机/底盘/串口 **20 项**通过。
- 运行继续到约 110 秒时出现 2 发打在非待激活靶的无效命中（不计分、不扣分）；这是换靶过渡的已知现象，已写入技术文档的优化方向。

> 数据口径：主表按复位后 0–100 秒统计；视频 `03` 是同一轮的 96 秒相机录屏。详细口径和日志说明见 [evidence/README.md](submission/evidence/README.md) 与 [技术文档](submission/技术文档.md) §3.5。技术文档只使用当前版本可复核的记录，不引用历史上没有留存原始脚本的“漂亮数字”。

## 五分钟复现

仓库默认分支是 `main`，**必须显式使用 `real` 分支**；`midterm` 已同步到同一提交，`main` 只保留初始基线。

```bash
git clone -b real --recursive https://github.com/xfggg9/robomini-2027.git
cd robomini-2027

source /opt/ros/jazzy/setup.bash
tools/setup_env.sh          # 检查环境
tools/build_all.sh          # 构建仿真（若未构建）与视觉工作区

# 现实相机 ②：真实画面 + 检测标注
# 需要外置相机；设备默认使用稳定 by-id，缺失时会报错而不是误开内置相机
tools/run_real.sh

# 仿真 ①③④：一键仿真 + 检测 + 自瞄
tools/run_demo.sh
```

如果已经 clone 但没有指定分支：

```bash
git fetch --all
git checkout real
git submodule update --init --recursive
```

离线包（`submission/dist/robomini-2027-midterm-20261217.zip`）不需要 git，解压后按包内 `使用说明-考官版.md` 操作。当前离线包不包含 `.git` 和内部历史档案。

## 版本与分支

| 分支 | 内容 | 用途 |
|---|---|---|
| `main` | 初始基线（占位文件） | 仅历史 |
| `real` | 当前完整实现：仿真自瞄、现实相机、麦轮/STM32 | 评审使用 |
| `midterm` | 与 `real` 同步的同一提交 | 兼容旧入口 |

当前提交版本：tag **`midterm-20261217`**。`versions` 信息在离线包的 `版本信息.txt` 中。

## 工程结构

```text
vision/src/
├── robomini_vision_interfaces/   # RuneDetection / AimStatus
├── robomini_vision/              # 节点与算法：aimer、detection、pose、ballistic、predictor、controller、fire
│   └── test/                     # 视觉算法测试
└── robomini_vision_bringup/      # launch、sim.yaml
real/
├── nodes/                        # real_camera_node / real_detector_node
├── mono_vision.py                # 灰度灯条 mask
├── config/ launch/ tests/        # 现实路径配置与测试
├── chassis/                      # 麦轮 Python 内核（手动底盘）
└── stm32f407/                    # STM32F407 工程、固件、串口工具
sim/robomini_sim/                 # 官方仿真 submodule
tools/                            # 构建、运行、录制、评测、录包、文档生成、打包
submission/                       # 技术文档、使用说明、视频、标注图、证据、图
docs/                             # 内部工程档案与历史计划（非评委必读）
```

更详细的框图、软件架构、数据流和仓库说明见技术文档 §4。评委阅读顺序是 `submission/技术文档.md` → `submission/使用说明-考官版.md` → `submission/仓库访问说明.md`，不需要先读 `docs/` 下的内部任务书。

## 测试

```bash
cd vision/src/robomini_vision
python3 -m pytest test/ -q          # 34 passed

cd ../../..
python3 -m pytest real/tests -q     # 20 passed
```

算法模块（几何、弹道、预测、火控、检测）不依赖 ROS，可直接 pytest；节点只做 I/O 和状态编排。

## 常用命令

```bash
source tools/ros_env.sh

# 只启动仿真 / 只启动视觉
tools/run_sim.sh
tools/run_algo.sh

# 录包与离线评测
tools/record_bag.sh run_20261217_blue
python3 tools/eval/eval_run.py --duration 60 --out evidence/eval_blue

# 100 秒证据采集（录制 03 视频 + 日志 + 标注帧 + 评测）
DURATION=100 AMMO_QUOTA=100 tools/run_evidence.sh

# 大符四角点补充测试
tools/run_big_boundary.sh

# Markdown → PDF
python3 tools/md2pdf.py submission/技术文档.md submission/技术文档.pdf
```

`run_demo.sh` 默认录制 rosbag，不自动录像；`run_evidence.sh` 会录制 03 视频。具体区别见使用说明。

## 已知边界

- 现实相机没有标定内参/畸变/相机—云台外参和真实靶尺寸；现实路径**只显示、只做图像平面近似标注**，不做可信 3D 位姿，不控制云台/发射。
- 提交视频 `04_现实相机识别.mp4` 使用电脑屏幕靶测试，三态识别不稳定；它证明的是相机读入、显示和检测程序可运行，不是灯效可靠性。正式测试应使用发光 LED 标靶。
- 阶段最后一靶命中时，仿真会立刻切换灯态，`active_count` 从 4 回到 0，本地视觉命中确认会漏记；裁判计分不受影响，详见技术文档 §3.8。
- 大符的 `sine` 预测分支有合成测试，但本次 100 秒运行中发弹时没有触发；大符成绩主要靠 50 Hz 闭环与短时线性预测。
- 拾取车麦轮、机械臂和夹爪为手动操作；机械臂、实车云台和实车发射未接入自动算法。机械结构 URDF 不属于本算法仓库交付范围。

## 文档导航

| 文档 | 内容 |
|---|---|
| [submission/技术文档.md](submission/技术文档.md) | 评审主文档 |
| [submission/使用说明-考官版.md](submission/使用说明-考官版.md) | 操作手册 |
| [submission/证据说明](submission/evidence/README.md) | 100 秒运行与补充测试证据 |
| [docs/20-接口协议.md](docs/20-接口协议.md) | 话题、消息、坐标系、串口约定 |
| [docs/10-参数总表.md](docs/10-参数总表.md) | 数值与来源 |
| [docs/00-算法组任务书.md](docs/00-算法组任务书.md) | 早期任务书（历史/内部档案） |
| [docs/40-中期考核提交清单.md](docs/40-中期考核提交清单.md) | 早期提交清单（历史/内部档案） |

## 环境

Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic 8.15.0、Python 3.12。第一次拉取带上 `--recursive`，仿真位于 `sim/robomini_sim` submodule；版本与锁定 commit 见 `docs/10` 的 `SIM-01`。

## License

本仓库代码以 MIT 许可发布。规则手册、比赛资料和场地模型版权归赛事主办方/华南虎机器人实验室所有；参考的 RM 开源项目遵循各自许可证，本文只做思路借鉴，不复制其受限源码。
