# ROBOMINI 2027 · 机甲杯校队仓库

华南理工大学「机甲杯」校级比赛队伍仓库，覆盖机械 / 电控 / 算法三方向。

## 快速导航

| 入口 | 路径 | 说明 |
|---|---|---|
| 算法组任务书 | [`docs/00-算法组任务书.md`](docs/00-算法组任务书.md) | 三大板块方案、模块分层、参数需求，方案唯一事实源 |
| 参数总表 | [`docs/10-参数总表.md`](docs/10-参数总表.md) | **所有数值只在这里**；正文与代码一律按编号引用 |
| 接口协议 | [`docs/20-接口协议.md`](docs/20-接口协议.md) | 串口帧 / ROS 2 话题 / 坐标系 / 单位 |
| 标定与测试报告 | [`docs/30-标定与测试报告/`](docs/30-标定与测试报告/) | 相机内参、弹速-落点表、延迟测量、仿真通关记录 |
| 仿真平台 | [`sim/robomini_sim/`](sim/robomini_sim/) | `robomini_sim` 子模块，已锁定 commit |

## 目录结构（对应任务书 §1.3）

```
├── docs/                  # 单一事实源：任务书 / 参数总表 / 接口协议 / 测试报告
├── firmware/              # STM32F407：common, rc, chassis, arm, brush, storage, comm
├── vision/                # 上位机 ROS 2：config, hal, detector, solver,
│                          #   ballistic, predictor, controller, fire_control, launch
├── sim/                   # robomini_sim（submodule，锁定 commit）+ 部署说明
├── tools/                 # 离线拟合、录包回放、命中率/延迟统计
├── tests/                 # 单元测试 + SIL 用例清单
├── datasets/              # Git LFS：灯效样本、实车录包
├── .vscode/               # 工作区设置（settings.json）、推荐插件（extensions.json）
├── robomini-2027.code-workspace  # 多根工作区文件（放仓库根，相对路径才正确）
├── .gitignore / .gitattributes  # 构建产物排除 / Git LFS 规则
└── README.md
```

> 打开方式：`code robomini-2027.code-workspace`（或 VS Code 里 File → Open Workspace from File）。
> 该工作区含 8 个根：仓库根、docs、firmware、vision、sim、tools、tests、datasets。
> `.vscode/` 内的 `settings.json` 已把 Python 解释器指向 `/home/xfg/.venvs/robomini-2027`。

## 环境基线

| 项 | 版本 |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy |
| Gazebo | Harmonic / gz-sim 8.15.0 |
| CMake / 编译器 | 3.28.3 / GCC 13.3 (C++17) |
| 视觉与数学 | OpenCV 4.6.0 / Eigen 3.4.0 / Ceres 2.2.0 |
| 下位机 | gcc-arm-none-eabi 13.2.1（交叉编译下位机算法代码） |
| Python venv | `/home/xfg/.venvs/robomini-2027`（`--system-site-packages`） |
| IDE | VS Code 1.146.0 + 任务书 §1.2 A/B 所列插件 |
| 仿真 | `sim/robomini_sim` submodule @ `7cb6561` |
| Git | `main` 分支 + Git LFS + submodule 锁定 |

## 使用约定

- **数值只写进 `docs/10-参数总表.md`**；参数变更单独用 `params:` 提交，并按任务书 §3.8 执行回归清单。
- 分支：`main`（可演示/可提交）、`dev`（集成）、`feat/<模块ID>-<简述>`。
- 提交规范：Conventional Commits（`feat:` / `fix:` / `params:` / `docs:` / `test:`）。
- 大文件走 Git LFS，规则见 `.gitattributes`。
- 接口变更必须先改 `docs/20-接口协议.md` 再改实现。

## 下一步

按任务书 §2 分模块启动编码；参数回填前先更新 `docs/10-参数总表.md`。
