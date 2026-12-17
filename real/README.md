# 现实相机路径（真实环境算法）

本目录是**真实环境路径**的实现与入口，与仿真路径（`vision/` + `tools/run_demo.sh`）在目录、配置、运行流程上分离。

## 1. 这条路径做什么

```text
外置 OV9281 黑白相机（枚举名 LRCP V720P，型号 LRCP720P_OV9281；
默认设备 by-id: /dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0；
UVC, 1280×720@60, MJPG）
  → real/nodes/real_camera_node.py
      /camera/image_raw/compressed（JPEG）、/camera/camera_info
  → real/nodes/real_detector_node.py（OV9281 灰度灯条 + 5 靶板二维跟随）
      /vision/rune_detection、/vision/annotated；本地窗口直接显示标注图
```

- **只做**：OV9281 真实画面读取/显示 + 灰度灯条检测 + 5 靶板二维跟随 + 标注图显示。
- **不做**：云台/舵机转向、发射、弹道、火控；现实路径没有这些硬件，也不需要。
- **不会启动** Gazebo / 仿真相机 / `aimer_node`。

## 2. 运行

```bash
cd robomini-2027
source tools/ros_env.sh          # 或 source /opt/ros/jazzy/setup.bash + sim/vision install
tools/build_all.sh               # 首次需要构建视觉包

tools/run_real.sh               # 默认使用上面的 by-id；换设备才需要 CAMERA_DEVICE=<设备>
```

默认会打开两个窗口：

1. **ROBOMINI real camera**：OV9281 黑白真实画面（不叠加任何文字）；
2. **ROBOMINI annotated**：检测算法输出的标注图（`/vision/annotated`）。

无真实画面窗口、只看标注：

```bash
DISPLAY_WINDOW=false SHOW_ANNOTATED=true tools/run_real.sh
```

> 标注窗口由检测节点直接绘制；默认使用 1280×720@60 的 JPEG 压缩流（`REAL-07`），
> Hough 检测缩到 0.5 倍提速，避免大图经 ROS 转发导致卡顿。

只发布话题、远程查看：

```bash
DISPLAY_WINDOW=false SHOW_ANNOTATED=false tools/run_real.sh
ros2 run rqt_image_view rqt_image_view /vision/annotated       # 标注图（默认）
# 真实画面默认只走本地窗口；如需远程，可临时把 real.yaml 的 publish_raw 设为 true
```

**不自动录像**：按你的要求，现实路径不生成视频；需要时用系统录屏/手机录制窗口即可。

## 3. 检查相机

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id/
python3 -c "import cv2; c=cv2.VideoCapture('/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0'); print(c.isOpened(), c.get(3), c.get(4)); c.release()"
```

若打不开：确认用户在 `video` 组、设备未被其他程序占用（浏览器/会议软件常占用摄像头）；
可用 `CAMERA_DEVICE=/dev/v4l/by-id/...` 换设备。分辨率/帧率/设备在 `real/config/real.yaml` 调整。

> 当前机器上外置 LRCP V720P 枚举为 `/dev/video0`，`/dev/video2` 是内置相机；默认 by-id 不存在时
> `tools/run_real.sh` 会直接报错并列出设备，不会静默打开内置相机。

## 4. 边界与说明

- 现实路径没有云台反馈、真实靶尺寸/相机标定：`real_detector_node.py` 用**OV9281 灰度灯条 + 5 靶板二维跟随**；
  只用于真实画面标注，**不参与云台/发射控制**。
- 二维跟随只用图像平面信息，不保证真实 3D 位姿/尺寸精度；若后续需要真实位姿，需要另做相机标定与靶面几何。
- `real/control_disabled/` 仅说明：分支中保留的云台/发射算法**不提供现实入口、不启动**。
- 现实环境的视频由你自行运行并录制；提交包已包含 `submission/videos/04_现实相机识别.mp4` 作为示例，仓库不保存源视频。

## 5. 与仿真路径的关系

| 路径 | 入口 | 相机 | 是否启动云台/发射 | 用途 |
|---|---|---|---|---|
| 现实 | `tools/run_real.sh` | OV9281 黑白 UVC（默认 by-id；枚举名 LRCP V720P） | 否（代码保留但不启） | ② 真实相机画面 + 黑白检测 |
| 仿真 | `tools/run_demo.sh` | Gazebo 相机 | 是（完整打靶） | ①③④ 仿真识别/位姿/击打验证 |

仿真路径的说明见 `README.md` 与 `docs/46-双路径运行说明.md`。

## 6. 麦轮运动算法

见 `real/chassis/README.md`；纯 Python 内核（`real/chassis/`）+ host 测试 `real/tests/test_chassis.py`，
不依赖 ROS/GPIO。参数在 `real/config/chassis.yaml`；实车 HAL、L298N 引脚和编码器 CPR 已写入 STM32 工程（方向/电流仍需实车确认）。

STM32F407 完整控制工程、最终引脚与构建说明见 `real/stm32f407/README.md`。

## 7. 外置摄像头

内置摄像头切换为外置 USB 摄像头的选型、配置、驱动与传输协议说明见 `real/CAMERA.md`。

## 8. 黑白相机改造

OV9281 黑白相机、灰度灯条 mask、参考资料与待整定参数见 `real/MONO_VISION.md`。
