# 现实路径 · 四轮麦轮运动算法

本目录是**纯算法内核**（不依赖 ROS/GPIO），实车 HAL/引脚接线在 `real/nodes` 或下位机工程里接入。
所有改动只在 `real` 分支。

## 1. 坐标与几何（来自 URDF）

`第一版装配_URDF/zip_037_ZhengCheZhuangPei` 的装配坐标是：

- `DiPan_1`：x 前、z 横向、y 向下；
- 车体算法统一成 ROS REP-103：**x 前、y 左、z 上**；
- 映射：`x_body = x_urdf`，`y_body = -z_urdf`，`z_body = -y_urdf`。

由 `DiPan_1 → LunMaDaZhiJia_*` 的关节原点：

| 车体轮位 | URDF 支架 | URDF 原点 (x,y,z) | 车体 (x,y) |
|---|---|---|---|
| LF | `LunMaDaZhiJia_3` | (0.100, -0.003, -0.103) | (+0.100, +0.103) |
| RF | `LunMaDaZhiJia_6` | (0.100, -0.003, +0.103) | (+0.100, -0.103) |
| LR | `LunMaDaZhiJia_4` | (-0.100, -0.003, -0.103) | (-0.100, +0.103) |
| RR | `LunMaDaZhiJia_5` | (-0.100, -0.003, +0.103) | (-0.100, -0.103) |

因此标称：

- 轴距 = 0.200 m（半轴距 0.100 m）
- 轮距 = 0.206 m（半轮距 0.103 m）

轮轴方向：支架局部 x 轴在 DiPan 系内为 ±z（横向），左/右轮轴向**朝内**镜像；
这确认了它们是横向轴麦轮。**URDF 没有导入麦轮网格**，只有 `LunMaDaZhiJia` 支架和
`JGB37_520` 电机，所以无法从文件得到真实轮径/轮心偏移；按用户要求暂取 **80 mm**。

## 2. 算法

- 逆解（X 型 45° 辊子，官方 ±1 系数，**不乘 cos45°**）：
  ```
  v_LF = vx - vy - k*wz
  v_RF = vx + vy + k*wz
  v_LR = vx + vy - k*wz
  v_RR = vx - vy + k*wz
  k = (轴距 + 轮距)/2 = 0.203 m
  ```
- 超限时**四轮同比例缩放**，不做逐轮独立截断；
- `MotorConfig` 做轮缘线速度 ↔ 电机 RPM ↔ duty 换算；
- 编码器参数未知时拒绝用 ticks 计算里程计，避免错误常数；
- 里程计按轮位移正解积分；有陀螺 yaw 时优先使用陀螺航向；
- `ChassisController` 对车体 vx/vy/wz 限幅并限制加速度；
- `FieldLimits` 只用 FLD-01 外廓（5000×4500、护栏 30 mm、安全余量）；
  中央高地/坡道默认**不**在运动层硬编码，避免把可爬坡误判为墙。

## 3. 使用

```bash
# 纯算法演示（无 ROS/硬件）
python3 -m real.chassis.demo --vx 0.10 --vy 0.00 --wz 0.00
python3 -m pytest real/tests/test_chassis.py -q
```

```python
from real.chassis import ChassisGeometry, MecanumModel, MotorConfig

g = ChassisGeometry(wheel_radius=0.040)
m = MecanumModel(g, MotorConfig(nominal_rpm=37.0))
cmd = m.solve(vx=0.10, vy=0.0, wz=0.0)
print(cmd.wheel_linear_mps, cmd.duty)
```

参数见 `real/config/chassis.yaml`。实车接入顺序：
`cmd_vel → ChassisController → MecanumModel → duty → L298N HAL`；
反馈 `encoder ticks → Odometry`。

## 4. 已排查/规避的旧实现问题

- 旧 AI 代码把麦轮公式乘了 `cos45°`，导致轮速只有 70.7%、里程计约 141%；本实现用 ±1；
- 旧代码只在车体层限幅，轮速可能超出电机能力；本实现按轮速等比饱和；
- 旧代码把占位轮径/轮序当成默认值且无告警；本实现显式配置、未知编码器禁用里程计；
- 旧代码缺少轮序/极性；本实现 `WHEEL_NAMES`、`encoder_signs` 显式配置，测试锁定 LF/RF/LR/RR；
- 旧代码无绝对尺度测试；本实现有 `vx=0.1 → 轮缘 0.1 m/s`、轮径/RPM 绝对换算测试。

## 5. 仍需实车/机械确认

1. **GunLun 两轮**：`DiPan_1` 前部还有 `GunLunMaDaZhiJia_1/2`（x=+0.143，z=±0.067）及 JGB37 电机；
   文件无法判断它们是地面接触的主动/被动滚轮、还是机构件。当前四轮麦轮模型**未包含**它们；
   若它们接触地面，需要给出轮径、是否驱动、是否全向，再扩成 6 轮模型。
2. **真实轮径/轮心偏移**：URDF 未导入麦轮网格；80 mm 是回退值；轮心是否在支架原点需实测。
3. **辊子布置**：无麦轮网格，无法确认 X/O 布局和左/右旋成对；当前按 X 型、左/右镜像实现。
4. **JGB37-520 具体型号**：37 是输出轴 r/min 还是 1:37 减速比？编码器 CPR/四倍频？
   是否直接驱动轮/同步带总减速比？这些决定绝对速度与里程计。
5. **L298N 数量/接线**：一片只有 2 路 H 桥，四轮需 2 片；需要主控型号、PWM/IN1/IN2 引脚、
   电机通道映射、正反转极性、最大占空比与急停/使能。
6. **场地可通行性**：外廓 5.0×4.5 m、护栏 200 mm/30 mm 已确认；中央高地 2.8×2.293 m、
   100/200/300 mm 平台、10°/30° 坡道是否允许底盘通过、起始位姿与禁区，需规则/机械确认。
7. **车体原点**：当前取四轮支架几何中心；如机械定义的车体原点/旋转中心不同，需给偏移。

## 6. 文件

| 文件 | 作用 |
|---|---|
| `kinematics.py` | 几何、逆解/正解、饱和 |
| `motor.py` | JGB37-520 RPM/duty/编码器换算 |
| `controller.py` | 车体限幅、加速度限制 |
| `odometry.py` | 轮位移/编码器里程计 |
| `field.py` | 场地外廓安全矩形 |
| `hal.py` | L298N 逻辑映射（无 GPIO） |
| `demo.py` | 命令行演示 |
| `../../tests/test_chassis.py` | host 测试 |
