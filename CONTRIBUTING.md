# 贡献指南（速览）

> 本文件只列高频规则；完整规范见 [`docs/41-开发与评审规范.md`](docs/41-开发与评审规范.md)。
> 接口契约见 [`docs/20-接口协议.md`](docs/20-接口协议.md)，全部数值见 [`docs/10-参数总表.md`](docs/10-参数总表.md)。

## 开始之前

1. 读 [`docs/00`](docs/00-算法组任务书.md) §0–§2（范围、架构、真值隔离）与 [`docs/41`](docs/41-开发与评审规范.md)。
2. 按 [`README.md`](README.md) Quickstart 搭好环境，跑通 `tools/run_demo.sh`。仓库默认分支是 `main`，首次 clone 后须 `git checkout real`；使用 `git clone -b real --recursive` 更稳妥。
3. 确认当前阶段：当前实现分支 `real` 已含**算法仿真 + 现实相机路径 + 麦轮底盘/STM32 固件与串口 v2**；`midterm` 与 `real` 同步为同一提交，tag 为 `midterm-20261217`；实车云台/发射等按 `TBD-*` 在后续回填。

## 分支与提交

| 项 | 规则 |
|---|---|
| 分支来源 | 从 `real` 切出；命名 `feat/<模块>-<简述>`、`fix/<简述>`、`docs/<简述>`、`params/<编号>-<简述>` |
| 合入方向 | 功能分支 → `real`（当前实现主线）；`midterm` 与 `real` 同步为同一提交，tag `midterm-20261217` 打在该提交；`main` 仅作初始基线，不合并 |
| 提交格式 | Conventional Commits，如 `feat(detector): 增加 pending 去抖` |
| 参数提交 | 单独 `params: <编号> <摘要>`，不与功能代码混提 |
| 禁止 | 直接 push `main`；提交构建产物、`evidence/`、大图、密钥；跨模块大改混在一起 |

## 提 PR 前自检

- [ ] `tools/build_all.sh` 通过
- [ ] 相关测试 / 回归通过：`(cd vision/src/robomini_vision && python3 -m pytest test/ -q)`、`python3 -m pytest real/tests -q`，或 `docs/00` §5.2 的 R-xx
- [ ] 新增数值都登记在 `docs/10`，代码中按编号注入，无硬编码
- [ ] 接口 / 消息 / 单位变更已先改 `docs/20` 并升版本
- [ ] 主链路未订阅真值（`docs/20` §6 静态检查为 OK）
- [ ] 文档同步（模块说明 / 参数表 / SOP / PR 描述）
- [ ] 证据路径已写入 PR（截图、录包、评测报告）

## 评审与合并

- 普通代码：算法组内 1 人 approve；坐标系 / 弹道 / 火控：2 人（含模块负责人）。
- 接口、参数、坐标系变更：算法 + 电控会签，并跑 R-11 / R-12。
- 使用 squash merge，标题保持 Conventional Commit 格式；合并后删除源分支。
- 评审意见 24 h 内给出；阻塞问题请用「Request changes」并写清复现方式。

## 参数与接口变更

- 参数：先改 `docs/10`（状态 / 来源 / 日期）→ 同步 `sim.yaml` 或代码默认值 → 单独 `params:` 提交 → 跑回归。
- 接口：先改 `docs/20` → 同步 `docs/00` / `docs/10` → 代码与文档同一 PR → 双人会签。
- 详细流程：`docs/10` §7、`docs/20` §12、`docs/41` §5。

## 代码风格

- 视觉以 Python 节点为主（固件为 C）：snake_case 命名、4 空格、单行 ≤100 字符、公共函数带 docstring（注明单位与坐标系）。
- 几何 / 弹道 / 预测 / 火控判定写成纯函数模块（无 ROS 依赖），便于单测。
- 禁止魔法数；日志统一用 `rclpy` logger，禁止 `print` 调试；异常不得静默吞掉。
- 话题 / 消息 / 配置命名见 `docs/20`；仿真 launch 与参数 YAML 放 `robomini_vision_bringup`（`sim.yaml`），现实相机配置在 `real/config/real.yaml`。

## 协作节奏

- 每日站会：昨天进展 / 今日目标 / 阻塞；阻塞当天升级。
- 每周五：演示 + 回归检查，录屏与指标表归档到 `docs/30`。
- 阶段评审：按 `docs/00` §5.2 判定是否进入下一阶段；未通过不并行推进。
- 当前阶段：中期交付（仿真 + 现实相机 + 底盘/固件均已实现）；测试入口为 `vision/src/robomini_vision/test` 与 `real/tests`，根目录 `tests/` 仅保留说明。

## 问题与联系

- 参数缺失 / 环境问题：先查 `README` 常见问题与 `docs/00` 附录 B。
- 规则理解分歧：以 R1–R4 原文 + `docs/10` 编号为准，提交算法负责人确认。
- 安全问题（误开火、失联、限位）最高优先级，立即停测并在站会通报。
