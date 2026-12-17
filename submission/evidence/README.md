# 提交证据目录

本目录只放与本次评审主结果直接相关的证据，避免混入不同轮次的历史数据。

| 文件 | 内容 |
|---|---|
| `demo.log` | 2026-12-17 蓝方 100 秒运行的日志（运行阶段；末尾以注释说明清理输出已省略） |
| `final_run_results.md` | 主结果摘要与统计口径 |
| `big_boundary.json` / `big_boundary.md` | 大符四角点补充测试 |
| `aim_status_fire_sample.json` | 发弹时刻一次 `AimStatus` 采样 |
| `real_camera_check.log` | 现实相机节点链路自检（非 04 视频） |

- 主结果：复位后 100 秒，3300 分、65 发、64 个计分命中、12 次阶段/轮完成、扣分 0。
- 100 秒窗口内没有无效命中；约 110 秒时出现 2 发 `not_pending` 无效命中，不计分、不扣分。
- 本地 `AimStatus.hits` 不是裁判计分，受阶段最后一靶 `active_count` 从 4 回到 0 的影响会偏低。
- `real_camera_check.log` 证明的是真实相机链路能读图并运行检测，不证明屏幕靶三态可靠；三态可靠性应以 LED 标靶测试为准。
