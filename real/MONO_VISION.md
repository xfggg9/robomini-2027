# OV9281 黑白相机视觉（real 分支）

当前 real 分支只实现 **OV9281 黑白模式**：灰度灯条 mask + 五靶板 Hough/二维跟随。

## 1. 目标与硬件

- 相机：**OV9281 黑白**，全局快门，USB（UVC），4 mm 镜头，水平 FOV 约 **50°**；
- 实机设备：LRCP V720P UVC（枚举名 `LRCP V720P`，型号 `LRCP720P_OV9281`；1280×720 支持 120 fps，MJPG）；
  默认设备 by-id `/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0`
  （当前机器上 LRCP V720P 枚举为 `/dev/video0`；`/dev/video2` 可能是内置相机）；
- 采集配置：1280×720 @ 60 fps，MJPG；Hough 降到 0.5 倍；
- 黑白相机不区分红/蓝方；现实路径的三态只做二维近似（PENDING 由灯条簇数量+最近槽位，ACTIVE 由槽位 ROI 亮比），
  不做严格 4 条/2 条判定；几何、时序按五靶板/槽位结构处理；
- 5 靶板 Hough / 二维跟随采用几何方案；灯条 mask 使用灰度。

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
   - 可借鉴：以“五点结构”作为整体约束（五靶环）而不是孤立单灯条；本实现使用
     五靶板圆拟合 + 5 槽位结构约束，不依赖颜色。
4. **OpenCV 官方文档**
   - Otsu/固定/自适应阈值、形态学、`findContours`/层级、HoughCircles；
   - 本实现用可配置阈值模式，不把某一个阈值写死为硬件事实。
5. RoboMaster OSS：https://github.com/robomaster-oss
   - 未检索到直接可复用的“OV9281 黑白能量机关”官方实现；主要以灰度/轮廓/几何方案借鉴。

> 只借鉴算法结构与参数化思路，不复制 GPL/无许可证项目代码。

## 3. 模块与实现

### `real/mono_vision.py`

- `MonoParams`：阈值模式、阈值、反转、模糊、CLAHE、自适应 block/C、形态学核/模式；
- `mono_mask(bgr, params)`：灰度 → （可选 CLAHE/模糊）→ Otsu/fixed/adaptive →
  （可选开/闭运算）→ 单通道 0/255 mask；
- 所有参数通过 ROS 参数下发，默认值只是**到货后待整定初值**。

### `real/nodes/real_detector_node.py`

- 当前 real 节点只构造 `mono_mask`，`RealDiskTracker.process(bgr, mask)` 使用外部灰度 mask；
- 处理流程：`mono_mask` → `find_bars`/`cluster_bars` → 五靶板/槽位/二维跟随；
- 1280×720 全图 Hough 较慢，`hough_scale=0.5`：先缩到 640×360 做 Hough，再按比例还原；
  在 1280×720 输入上实测检测约 2.8 fps → 约 12 fps（具体以实车为准）；
- 现实路径 PENDING/ACTIVE 只做近似：PENDING = 存在 ≥ `pending_min_bars` 条灯条的簇并取最近槽位，
  ACTIVE = 其余槽位 ROI 亮比 ≥ `slot_lit_ratio_active`；当前节点与 `real.yaml` 只保留
  `pending_min_bars` 与 `slot_lit_ratio_active`，不做严格 4 条/2 条判定，也不使用红蓝颜色；
- 包含 repo root path bootstrap，保证脚本直接启动时能导入 `real.mono_vision`。

### `real/config/real.yaml`

- 相机：1280×720@60、MJPG、`hfov_deg=50`（OV9281+4 mm）；
- 相机 `device` 默认为 LRCP V720P 的稳定 by-id（见 §1；当前机器枚举为 `/dev/video0`），分辨率/帧率/FOV 按当前 OV9281 配置；
- 只包含 `mono_*` 参数，不含 `hsv_*`/`color_mode`，real 路径只做黑白；
- 灯条面积/聚类参数按 1280×720 给出初值并标注“到货后整定”。

### 范围与接口

- 当前 real 运行路径只加载灰度方案；
- 仿真路径 `vision/` 独立，不在本模块范围内；
- 5 靶板拟合、二维跟随、标注/话题结构保持现有接口。

## 4. 影响范围

| 文件 | 影响 |
|---|---|
| `real/mono_vision.py` | 灰度 mask 实现 |
| `real/nodes/real_detector_node.py` | OV9281 黑白单模式，输入灰度 mask |
| `real/config/real.yaml` | 相机/黑白参数 |
| `real/tests/test_mono_vision.py` | 灰度 mask host 测试 |
| `real/MONO_VISION.md` | 本说明 |

仅涉及 `real/` 视觉路径；不涉及仿真、麦轮、底盘；不发布云台/火控命令。

## 5. 后续待确认/整定参数

- 已确认 LRCP V720P 的 MJPG/1280×720@120/1280×800@120（当前机器上 LRCP V720P 枚举为 `/dev/video0`；
  默认按 by-id 使用）；当前配置 60 fps；
- `mono_threshold_mode` 选 Otsu/fixed/adaptive；`mono_threshold` 只在 fixed 用；
- `mono_blur_kernel`、`mono_clahe_*`、`mono_morph_*`；
- `bar_area_min/max`、`bar_min_side/max_side`、`bar_max_aspect`、`cluster_distance`；
- `pending_min_bars`、槽位亮比阈值（现实路径只用 `slot_lit_ratio_active`）；
- `hough_scale`（当前 0.5，影响速度/小靶检测，TBD）；
- OV9281 4 mm 的实际 FOV/畸变/安装距离；必要时改 `hfov_deg`；
- 若现场有白色反光/场地灯，需要增加 ROI/时序过滤或改为 adaptive 模式。


## 6. 电脑屏幕靶的已知限制

在 OV9281 黑白相机 + 电脑屏幕显示靶图的测试中，五靶几何可以被 Hough 检测，但灯条三态/开关状态不稳定。原因包括：

1. 屏幕是**大面积白底**，与“亮灯条-暗背景”的灰度阈值模型不匹配；全局 Otsu 会把白底判成前景（实测 mask 占比可达约 2/3），槽位 ROI 亮比失去区分度；
2. 屏幕刷新/PWM 条纹、相机曝光、摩尔纹、屏幕反光会让灯条灰度随时间波动；
3. 黑白相机没有颜色信息，不能利用蓝色/红色灯条与白色背景的色差；
4. 屏幕上的灯条不是高亮 LED，亮度/对比度不足以稳定判定灯条状态。

**结论**：这不是 OV9281 无法识别靶盘几何，而是“屏幕测试条件 + 全局灰度阈值”的缺陷。中期视频应使用**发光 LED 标靶**；如果只能用屏幕，应显示**黑底、高亮、纯白/蓝灯条**并采用每靶局部 ROI 阈值，且屏幕测试结果不能作为最终开关状态可靠性的唯一证据。
