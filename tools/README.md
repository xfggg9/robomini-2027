# tools · 脚本

| 脚本 | 用途 |
|---|---|
| `setup_env.sh` | 检查 ROS 2 Jazzy / Gazebo / OpenCV / colcon 环境并打印版本 |
| `build_all.sh` | 构建 vision 工作区（自动 source 仿真 underlay） |
| `run_sim.sh` | 启动仿真（固定参数组合 + 唯一 partition） |
| `run_algo.sh` | 启动视觉节点（仿真已启动时） |
| `run_demo.sh` | 一键：仿真 + 视觉 + 录制证据 + 跑四阶段 |
| `run_real.sh` | 现实相机路径：真实画面 + 检测 + 标注显示（不启仿真/云台/发射） |
| `run_sim_videos.sh` | 仿真 01 原始相机画面 / 02 标注图视频（无 aimer/发弹） |
| `record_bag.sh` | 录制指定话题到 `evidence/bags/` |
| `record_raw_video.py` | `/camera/image_raw` 原始画面 30 fps 录 mp4（无叠加/文字） |
| `record_topic_video.py` | 任意图像话题录 mp4 |
| `big_boundary_test.py` / `run_big_boundary.sh` | 大符 a/ω 四角点边界验证 |
| `md2pdf.py` | Markdown → PDF（技术文档/使用说明） |
| `eval/eval_run.py` | 离线评估：识别准确率、位姿误差、命中率、超发数 |
| `eval/summary.py` | 从 rosbag / 日志生成 Markdown 统计表 |

所有脚本默认使用 `SIM_SIDE` / `SIM_PARTITION` 环境变量，禁止并行实例共用 partition。
