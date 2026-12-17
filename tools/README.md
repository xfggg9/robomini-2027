# tools · 脚本

| 脚本 | 用途 |
|---|---|
| `setup_env.sh` | 检查 ROS 2 Jazzy / Gazebo / OpenCV / colcon 环境并打印版本 |
| `build_all.sh` | 构建 vision 工作区（自动 source 仿真 underlay） |
| `run_sim.sh` | 启动仿真（固定参数组合 + 唯一 partition） |
| `run_algo.sh` | 启动视觉节点（仿真已启动时） |
| `run_demo.sh` | 一键：仿真 + 视觉 + 录制证据（bag + 日志）；默认 `AMMO_QUOTA=100`、`RECORD=1`，可用 `SIM_SIDE` / `SIM_PARTITION` / `AMMO_QUOTA` / `RECORD` 覆盖 |
| `run_real.sh` | 现实相机路径：默认 LRCP V720P by-id，启动 `real_camera_node` + `real_detector_node`（节点直接显示真实/标注窗口），不启仿真/云台/发射；可用 `CAMERA_DEVICE` / `DISPLAY_WINDOW` / `SHOW_ANNOTATED` 覆盖 |
| `run_evidence.sh` | 证据采集：仿真 + 视觉三节点 + 标注/录像 + 自动评测 + 状态快照；默认 `DURATION=90` s、`AMMO_QUOTA=200`，输出 `demo.log`、`annotated/*.png`、`videos/03_打靶视频.mp4`、`eval.json` / `eval.md` 等。01/02 视频不由本脚本生成 |
| `run_sim_videos.sh` | 仿真 01 原始相机画面 / 02 标注图视频（无 aimer、无发弹）；03 打靶视频由完整打靶流程另录 |
| `record_bag.sh` | 录制指定话题到 `evidence/bags/` |
| `record_raw_video.py` | `/camera/image_raw` 原始画面 30 fps 录 mp4（无叠加/文字） |
| `record_topic_video.py` | 任意图像话题录 mp4 |
| `big_boundary_test.py` | 大能量机关 a/ω 四角点边界测试核心（通过 `/rune/set_mode` 固定参数，输出 JSON/Markdown；默认 `--settle 1.0`） |
| `run_big_boundary.sh` | 启动仿真并跑 `big_boundary_test.py` 四角点，调用参数 `--timeout 30 --settle 0.1`，输出 `big_boundary.json` / `big_boundary.md` |
| `md2pdf.py` | Markdown → PDF（技术文档/使用说明） |
| `eval/eval_run.py` | 离线/在线评测：位姿/角度误差、命中率、发弹与延迟统计（仅评测脚本订阅真值，不进主链路） |
| `make_submission.py` | 组装中期提交包（目录 + zip；`--name` / `--out` / `--no-zip`） |

所有脚本默认使用 `SIM_SIDE` / `SIM_PARTITION` 环境变量，禁止并行实例共用 partition。上表默认值以脚本当前实现为准。
