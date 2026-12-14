[init] 当前 score=150 mode_hits=[5, 0, 0, 0]

===== 边界组 a=0.780 ω=1.884（min a / min ω）=====
[reset] ok
[set_mode] True 已切换: mode=big, round=1, a=0.7800, omega=1.8840
[result] 5靶完成=True 命中=5 发弹=5 用时=7.6s 命中率=100.00%

===== 边界组 a=0.780 ω=2.000（min a / max ω）=====
[reset] ok
[set_mode] True 已切换: mode=big, round=1, a=0.7800, omega=2.0000
[result] 5靶完成=True 命中=5 发弹=6 用时=9.4s 命中率=83.30%

===== 边界组 a=1.045 ω=1.884（max a / min ω）=====
[reset] ok
[set_mode] True 已切换: mode=big, round=1, a=1.0450, omega=1.8840
[result] 5靶完成=True 命中=5 发弹=6 用时=8.9s 命中率=83.30%

===== 边界组 a=1.045 ω=2.000（max a / max ω）=====
[reset] ok
[set_mode] True 已切换: mode=big, round=1, a=1.0450, omega=2.0000
[result] 5靶完成=True 命中=5 发弹=5 用时=8.2s 命中率=100.00%

| 组 | a | ω | 5 靶完成 | 命中 | 发弹 | 用时 s | 命中率 |
|---|---|---|---|---|---|---|---|
| min a / min ω | 0.780 | 1.884 | 是 | 5 | 5 | 7.6 | 100% |
| min a / max ω | 0.780 | 2.000 | 是 | 5 | 6 | 9.4 | 83% |
| max a / min ω | 1.045 | 1.884 | 是 | 5 | 6 | 8.9 | 83% |
| max a / max ω | 1.045 | 2.000 | 是 | 5 | 5 | 8.2 | 100% |

[json] 原始采集路径 `/home/xfg/robomini-2027/submission/raw/big_boundary5/big_boundary.json`（大体积 raw 中间数据已清理；本文件保留结果摘要）
