# tests · 测试说明

根目录 `tests/` 仅保留本说明，**不是测试入口**；旧 `tests/unit`、`tests/sil` 已废弃。实际测试位于：

| 位置 | 内容 | 运行 |
|---|---|---|
| `vision/src/robomini_vision/test/` | 仿真/算法单测（几何、弹道、预测、火控、检测） | 见下方命令 |
| `real/tests/` | 现实检测逻辑、串口 v2 协议、麦轮底盘 | 见下方命令 |

```bash
(cd vision/src/robomini_vision && python3 -m pytest test/ -q) # 34 passed
python3 -m pytest real/tests -q                               # 20 passed
```

回归门槛与 R-xx 见 `docs/00-算法组任务书.md` §5.2；测试记录写 `docs/30-标定与测试报告/`。测试结果以当前提交实际运行输出为准。
