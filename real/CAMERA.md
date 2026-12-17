# 现实路径摄像头选型与切换（OV9281 黑白）

**当前已完成切换：**

- 设备：LRCP V720P（UVC，枚举名 `LRCP V720P`，型号 `LRCP720P_OV9281`；传感器按 OV9281 黑白使用）；默认设备路径为稳定 by-id：
  `/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0`
  （当前机器上该 by-id 指向 `/dev/video0`；`/dev/video2` 可能是内置相机，不要依赖 `/dev/videoN`）
- 采集：1280×720 @ 60 fps、**MJPG**（相机实际支持 120 fps）
- 镜头：4 mm，水平 FOV 约 50°
- 检测：`real_detector_node.py` 只使用**灰度灯条**，不再使用 HSV/color 双模式
- 当前实机 v4l2 设置（可调）：
  ```bash
  CAMERA_DEVICE=/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0
  v4l2-ctl -d "$CAMERA_DEVICE" --set-ctrl=auto_exposure=1
  v4l2-ctl -d "$CAMERA_DEVICE" --set-ctrl=exposure_time_absolute=50
  v4l2-ctl -d "$CAMERA_DEVICE" --set-ctrl=gain=48
  v4l2-ctl -d "$CAMERA_DEVICE" --set-ctrl=white_balance_automatic=0
  v4l2-ctl -d "$CAMERA_DEVICE" --set-ctrl=white_balance_temperature=4600
  ```
  这些是当前室内场景初值；到现场需按曝光/反光重新整定。

> 设备重插后 video 编号可能变化；**仓库默认已使用上面的 by-id 路径**；
> 若 by-id 不存在，先用 `v4l2-ctl --list-devices` / `ls -l /dev/v4l/by-id/` 确认外置相机是否插入。

## 1. 推荐档位与关键规格

| 档位 | 分辨率/帧率 | 适用 |
|---|---|---|
| **首选** | **1280×720 @ 60 fps** | 旋转靶/灯条检测，画面完整、延迟低；USB3 更稳 |
| 次选 | 1920×1080 @ 60 fps（USB3） | 需要更大视场/更远距离，CPU/带宽更高 |
| 最低 | 1280×720 @ 30 fps | 预算/带宽受限，仍明显优于 640×480 |
| 高速档 | 640×480 @ 120 fps | 只做高速触发/观测，视场较小，不优先 |

**关键规格：**

- **UVC（USB Video Class）标准摄像头**：Linux 内核 `uvcvideo` 直接识别，无需厂商驱动；
- **USB 3.0** 优先（USB2 跑 720p60 通常只能 MJPG，1080p60 带宽不够）；
- **全局快门（global shutter）优先**；预算有限时 60 fps + 短曝光 rolling shutter 也可用；
- **手动曝光/增益/白平衡/对焦锁定**；自动曝光会在灯条明暗变化时抖动；
- 当前使用 **4 mm 镜头，水平 FOV 约 50°**；OV9281 为黑白传感器；
- 支持 **MJPG 或 YUYV/NV12** 输出，帧率稳定、延迟低；
- 抗闪烁 50 Hz（国内灯光），曝光时间尽量 ≤ 1/100 s（旋转靶再短）。

不建议：4K@30（CPU/带宽/延迟差）、非 UVC 工业相机（GigE/USB3 Vision）、需要厂商 SDK 的深度/双目模块。

## 2. 切换步骤（Linux）

```bash
# 1) 找到外置摄像头的 capture 节点（UVC 常出现一个采集节点 + 一个元数据节点）
v4l2-ctl --list-devices
ls -l /dev/video* /dev/v4l/by-id/

# 2) 查看支持的分辨率/帧率/格式
CAMERA_DEVICE=/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0
v4l2-ctl -d "$CAMERA_DEVICE" --list-formats-ext

# 3) 试打开（默认即使用上面的 by-id；只有换设备时才需要设置 CAMERA_DEVICE）
tools/run_real.sh
```

`run_real.sh` 在 by-id 不存在时会直接报错并打印 `v4l2-ctl --list-devices`，不会静默打开内置相机。

`tools/run_real.sh` 已支持 `CAMERA_DEVICE`；`real/config/real.yaml` 里对应：

```yaml
real_camera_node:
  ros__parameters:
    device: "/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0"
    # 稳定 by-id；当前机器上指向 /dev/video0
    width: 1280
    height: 720
    fps: 60.0
    fourcc: "MJPG"             # USB2 或高帧率优先 MJPG；USB3 可试 YUYV
    publish_raw: false         # 现实路径默认只发 JPEG，避免大图卡顿
    publish_compressed: true
    jpeg_quality: 80
```

`real_detector_node` 默认 `max_rate: 20`，720p 下 Hough + 5 靶板拟合约 12–20 fps；
若 CPU 足够可把 `max_rate` 提到 30，但不要直接跑满 60 fps 造成积压。

## 3. 代码/配置层面还要注意

1. **默认用 by-id，不依赖 videoN**：外置 USB 摄像头编号可能变化（当前 LRCP 是 `/dev/video0`，`/dev/video2` 是内置相机）；先 `v4l2-ctl --list-devices` 和 `ls -l /dev/v4l/by-id/`。
2. **格式/带宽**：USB2 下 720p60 通常必须 `MJPG`；`YUYV` 未压缩，带宽/CPU 高，可能掉帧。
3. **曝光/白平衡**：当前节点只设置分辨率/帧率/FOURCC；建议先用 `v4l2-ctl` 固定：
   ```bash
   CAMERA_DEVICE=/dev/v4l/by-id/usb-LRCP_V720P_LRCP_V720P_200901010001-video-index0
   v4l2-ctl -d "$CAMERA_DEVICE" --set-ctrl=auto_exposure=1
   v4l2-ctl -d "$CAMERA_DEVICE" --set-ctrl=exposure_time_absolute=50
   v4l2-ctl -d "$CAMERA_DEVICE" --set-ctrl=white_balance_automatic=0
   ```
   具体控件名以 `v4l2-ctl --list-ctrls` 为准；不同 UVC 相机支持项不同。
4. **缓冲延迟**：如出现“画面慢半拍”，可在 `real_camera_node.py` 打开后设置
   `cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)`（部分 V4L2 后端支持），并关掉不需要的
   `publish_view`/`publish_raw`。
5. **驱动**：标准 UVC 不需要额外厂商驱动；Ubuntu 自带 `uvcvideo`。建议装 `v4l-utils`：
   ```bash
   sudo apt install v4l-utils
   ```
   用户需在 `video` 组；相机不要被浏览器/会议软件占用。
6. **检测参数**：外置黑白相机视场/曝光变化后，`real.yaml` 的 `mono_*`、面积、聚类、Hough 参数需要重新整定；
   当前参数是 OV9281/1280×720 初值，不是最终标定。

## 4. 什么是“摄像头传输协议”（通俗解释）

可以把摄像头和电脑想象成两个人：

- **USB 线**是两人之间的“路”；
- **传输协议**是两人约定的“语言和规则”：怎么自我介绍、支持哪些分辨率/帧率/格式、
  什么时候开始/停止送画面、曝光/白平衡怎么调、每一帧数据怎么分块。

**UVC（USB Video Class）** 就是 USB 摄像头的“通用普通话”：

- 摄像头插上后，Linux 内核的 `uvcvideo` 驱动按 UVC 规则读它的能力（支持 MJPG/YUYV、
  720p60 等），创建 `/dev/video*`；
- OpenCV 再通过 V4L2 接口跟这个设备打交道；
- 因为是标准协议，**不需要装厂商驱动**，换一台 UVC 摄像头通常只改设备号/分辨率；
- 但协议也决定带宽：USB2 跑 1080p60 往往不够，需要 MJPG 压缩；USB3 才能轻松跑高分辨率高帧率。

如果换成 **GigE Vision / USB3 Vision / CSI / 厂商私有协议** 的工业相机，就相当于对方说方言：
需要厂商 SDK/驱动，OpenCV 不能直接 `VideoCapture`，代码要改采集层——当前阶段不建议。

## 5. 当前结论

- 已完成 **LRCP V720P（型号 LRCP720P_OV9281）/OV9281 黑白 UVC + 1280×720@60 + 4 mm/50°** 的接入；默认设备为上述 by-id（当前机器上指向 `/dev/video0`）；
- 当前不需要额外驱动，`v4l2-ctl` 只用于整定曝光/增益/白平衡；
- 检测已改为灰度灯条；不再需要彩色/双模式；
- 现场需要重调 `mono_*`、bar 面积/聚类、`hough_scale` 等参数。
