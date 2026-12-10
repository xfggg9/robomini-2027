# 现实路径摄像头选型与切换（内置 → 外置）

当前 `real/nodes/real_camera_node.py` 用 OpenCV `VideoCapture` 读 V4L2 摄像头，
默认 `/dev/video0`；外置摄像头只需换设备号/分辨率/帧率/格式，不需要改检测算法。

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
- 彩色、FOV 约 **60°–90°**，避免鱼眼畸变；靶子在 0.5–2 m 时 6 mm 左右镜头较合适；
- 支持 **MJPG 或 YUYV/NV12** 输出，帧率稳定、延迟低；
- 抗闪烁 50 Hz（国内灯光），曝光时间尽量 ≤ 1/100 s（旋转靶再短）。

不建议：4K@30（CPU/带宽/延迟差）、非 UVC 工业相机（GigE/USB3 Vision）、需要厂商 SDK 的深度/双目模块。

## 2. 切换步骤（Linux）

```bash
# 1) 找到外置摄像头的 capture 节点（UVC 常出现 video0 元数据 + video1 采集）
v4l2-ctl --list-devices
ls -l /dev/video*

# 2) 查看支持的分辨率/帧率/格式
v4l2-ctl -d /dev/video2 --list-formats-ext

# 3) 试打开（外置设备号以实际为准，常见 /dev/video2 或 /dev/video4）
CAMERA_DEVICE=/dev/video2 tools/run_real.sh
```

`tools/run_real.sh` 已支持 `CAMERA_DEVICE`；`real/config/real.yaml` 里对应：

```yaml
real_camera_node:
  ros__parameters:
    device: "/dev/video2"       # 外置摄像头 capture 节点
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

1. **设备号不一定是 video0**：外置 USB 摄像头常是 `video2`/`video4`；先 `v4l2-ctl --list-devices`。
2. **格式/带宽**：USB2 下 720p60 通常必须 `MJPG`；`YUYV` 未压缩，带宽/CPU 高，可能掉帧。
3. **曝光/白平衡**：当前节点只设置分辨率/帧率/FOURCC；建议先用 `v4l2-ctl` 固定：
   ```bash
   v4l2-ctl -d /dev/video2 --set-ctrl=auto_exposure=1
   v4l2-ctl -d /dev/video2 --set-ctrl=exposure_time_absolute=100
   v4l2-ctl -d /dev/video2 --set-ctrl=white_balance_automatic=0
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
6. **检测参数**：外置相机视场/曝光变化后，`real.yaml` 的 HSV/面积/Hough 参数可能需要重新整定；
   当前低照度参数面向打印图片，明亮 LED 场景应收紧。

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

## 5. 推荐结论

- 买/借一个 **USB3 UVC、1280×720@60、全局快门优先、支持手动曝光/白平衡** 的彩色相机；
- 先用 `v4l2-ctl` 固定曝光/白平衡，再按 `real/config/real.yaml` 改设备号和 720p60；
- 不需要额外驱动；需要关注 USB 带宽、MJPG/YUYV 格式和缓冲延迟；
- 换相机后重新检查 `real_detector_node` 的 HSV/面积/Hough 参数。
