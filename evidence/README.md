# evidence · 中期考核证据

本目录存放运行期生成的证据，生成物默认不入库（见根目录 `.gitignore`）。

`tools/run_evidence.sh` 默认写入 `evidence/runs/<时间戳>/`：

| 文件 | 说明 |
|---|---|
| `demo.log` | 仿真 + 三节点完整日志（含裁判「有效命中 / 阶段·轮完成」事件） |
| `annotated/*.png` | 灯效识别标注帧（5 Hz，用于第①题标注图） |
| `videos/03_打靶视频.mp4` | 四阶段打靶全程原始相机画面（30 fps） |
| `eval.json` / `eval.md` | 评测指标（锁定率、角度误差、开火帧误差、发球/命中） |
| `score.txt` / `rune.txt` / `status.txt` | 终态快照 |

其他工具：

- `camera_node` 参数 `record_mp4:=true`：相机画面按 30 fps 写 mp4。
- `tools/record_topic_video.py`：任意图像话题录 mp4（固定时钟写帧，时长=真实时长）。
- `tools/record_raw_video.py`：`/camera/image_raw` 原始画面 30 fps 录制，不绘制任何文字。
- `tools/big_boundary_test.py` / `tools/run_big_boundary.sh`：大符 a/ω 四角点边界验证。

提交用 01 原始相机画面 / 02 标注图视频由 `tools/run_sim_videos.sh` 单独生成（无 aimer/发弹）；03 打靶视频由 `run_evidence.sh` 生成。视频与标注图放在 `submission/videos/`、`submission/标注图/`（打包用，不入库）。
实测统计写入 `docs/30-标定与测试报告/35-仿真四阶段记录.md`。
