# OV9281 黑白相机视觉改造（real 分支）

## 0. 基线/回退信息

| 项 | commit |
|---|---|
| 原始视觉算法提交 | **`dd0e0c2`**（五靶板二维跟随、原 HSV 彩色算法） |
| 本改造前 `real` 分支 HEAD | **`f93234b`**（视觉+麦轮+文档） |
| 回退用 tag | `real-vision-original-dd0e0c2` / `real-vision-baseline-f93234b` |

原算法提交完整保留，没有 amend/rewrite；本次改造是新的 commit，彩色 HSV 路径仍保留，
可通过 `color_mode: "color"` 切回。

## 1. 目标与硬件

- 相机：**OV9281 黑白**，全局快门，USB（UVC），4 mm 镜头，水平 FOV 约 **50°**；
- 分辨率/帧率初值：1280×720 @ 60 fps，MJPG；
- 不再区分红/蓝方，只利用亮条数量（4=pending / 2=active）、几何、时序；
- 5 靶板 Hough / 二维跟随沿用原算法；仅灯条 mask 从 HSV 改为灰度。

## 2. 参考资料与可借鉴点

检索到的公开实现大多面向彩色相机，但其中的**灰度预处理、轮廓几何、层级/聚类**可借鉴：

1. **RMVL `RuneDetectorParam`**（RoboMaster 视觉库）
   - 链接：https://cv-rmvl.github.io/docs/2.3.0/db/db3/classrm_1_1para_1_1RuneDetectorParam.html
   - 可借鉴：灰度二值化、轮廓面积上下限、同心度/层级约束、靶心/靶盘结构参数化；
   - 注意：它仍用 R-B/B-R 做红蓝二值化，黑白相机不能直接照搬颜色判定。
2. **WUST-RM `awakening` 的 detect 文档**
   - 链接：https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/detect.md
   - 可借鉴：灰度阈值 + 形态学 + `findContours(RETR_TREE)`；轮廓长宽/倾角/填充率过滤；
     候选点按父轮廓分组、按距离 BFS 聚类、用外接矩形/最远点整理靶盘；ROI 优先减少背景干扰；
   - 说明：其颜色过滤/红蓝判断不适用于黑白。
3. **深圳大学 RobotPilots RM2026 能量机关五点识别**
   - 链接：https://bbs.robomaster.com/article/1939101
   - 可借鉴：以“五点结构”作为整体约束（五靶环）而不是孤立单灯条；本实现继续用
     五靶板圆拟合 + 5 槽位结构约束，不依赖颜色。
4. **OpenCV 官方文档**
   - Otsu/固定/自适应阈值、形态学、`findContours`/层级、HoughCircles；
   - 本实现用可配置阈值模式，不把某一个阈值写死为硬件事实。
5. RoboMaster OSS：https://github.com/robomaster-oss
   - 未检索到直接可复用的“OV9281 黑白能量机关”官方实现；主要以灰度/轮廓/几何方案借鉴。

> 只借鉴算法结构与参数化思路，不复制 GPL/无许可证项目代码。

## 3. 本次修改

### 新增 `real/mono_vision.py`

- `MonoParams`：阈值模式、阈值、反转、模糊、CLAHE、自适应 block/C、形态学核/模式；
- `mono_mask(bgr, params)`：灰度 → （可选 CLAHE/模糊）→ Otsu/fixed/adaptive →
  （可选开/闭运算）→ 单通道 0/255 mask；
- 所有参数通过 ROS 参数下发，默认值只是**到货后待整定初值**。

### 修改 `real/nodes/real_detector_node.py`

- 新增 `color_mode: mono | color`（当前默认 mono；color 保留原 HSV 算法）；
- `RealDiskTracker.process(bgr, mask=None)` 支持外部 mask；不传时保持原 HSV 行为；
- mono 模式：`mono_mask` → `find_bars`/`cluster_bars` → 原五靶板/槽位/二维跟随；
- 1280×720 全图 Hough 较慢，新增 `hough_scale=0.5`：先缩到 640×360 做 Hough，再按比例还原；
  在旧内置相机 1280×720 上实测检测约 2.8 fps → 约 12 fps（具体以实车为准）；
- 4 条亮=pending、2 条亮=active 的几何判断继续由原 `pending_min_bars`/`active_min_bars`
  和槽位 ROI 亮比完成；不再使用红蓝颜色。
- 增加 repo root path bootstrap，保证脚本直接启动时能导入 `real.mono_vision`。

### 修改 `real/config/real.yaml`

- 相机：1280×720@60、MJPG、`hfov_deg=50`（OV9281+4 mm）；
- `color_mode: "mono"`；
- 新增 `mono_*` 参数；
- 保留原 `hsv_*` 参数，`color_mode=color` 时继续使用；
- 灯条面积/聚类参数按 1280×720 给出初值并标注“到货后整定”。

### 保留/未改

- 原彩色 HSV 算法在 `color_mode=color` 下仍然可用；
- 仿真路径 `vision/`、`midterm`/`main` 未改；
- 未改 5 靶板拟合、二维跟随、标注/话题结构。

## 4. 影响范围

| 文件 | 影响 |
|---|---|
| `real/mono_vision.py` | 新增灰度 mask |
| `real/nodes/real_detector_node.py` | 增加 mono 模式；彩色路径保留 |
| `real/config/real.yaml` | 相机/黑白参数；默认 mono |
| `real/tests/test_mono_vision.py` | 灰度 mask host 测试 |
| `real/MONO_VISION.md` | 本说明 |

不影响：仿真、麦轮、底盘、主/中分支；不发布云台/火控命令。

## 5. 后续待确认/整定参数

- 到货后确认 `v4l2-ctl --list-formats-ext` 的 MJPG/YUYV、1280×720@60/120 实际支持；
- `mono_threshold_mode` 选 Otsu/fixed/adaptive；`mono_threshold` 只在 fixed 用；
- `mono_blur_kernel`、`mono_clahe_*`、`mono_morph_*`；
- `bar_area_min/max`、`bar_min_side/max_side`、`bar_max_aspect`、`cluster_distance`；
- `pending_min_bars`/`active_min_bars`、槽位亮比阈值；
- `hough_scale`（当前 0.5，影响速度/小靶检测，TBD）；
- OV9281 4 mm 的实际 FOV/畸变/安装距离；必要时改 `hfov_deg`；
- 若现场有白色反光/场地灯，需要增加 ROI/时序过滤或改为 adaptive 模式。
