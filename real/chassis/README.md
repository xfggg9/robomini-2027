# 现实路径 · 四轮麦轮运动算法

本目录是**纯算法内核**（不依赖 ROS/GPIO）；最终 STM32 工程见 `../stm32f407/`，实车引脚表也在那里。
当前实现主线为 `real` 分支（`midterm` 与 `real` 同步为同一提交）。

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
这确认了它们是横向轴麦轮。URDF 没有导入麦轮网格，轮径按用户后续确认取 **100 mm**；
轮心相对支架原点的偏移仍需实车复测。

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
- 编码器 11 PPR×270 减速比×4 倍频 = **11880 counts/轮转**；未标定时拒绝用 ticks 计算里程计；
- 里程计按轮位移正解积分；有陀螺 yaw 时优先使用陀螺航向；
- `ChassisController` 对车体 vx/vy/wz 限幅并限制加速度；
- 按最新需求为**人工驾驶**，不包含场地约束/路径规划；中央高地、坡道、外廓均不在运动层建模。

## 3. 使用

```bash
# 纯算法演示（无 ROS/硬件）
python3 -m real.chassis.demo --vx 0.10 --vy 0.00 --wz 0.00
python3 -m pytest real/tests/test_chassis.py -q
```

```python
from real.chassis import ChassisGeometry, MecanumModel, MotorConfig

g = ChassisGeometry(wheel_radius=0.050)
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

## 5. 已确认与仍需实车确认

### 已确认

- 四轮麦轮，X 型、左右镜像；
- 轮径 **100 mm**，轮心偏移暂按 0；
- JGB37-520：12 V、输出 37 r/min、减速比 1:270；
- 编码器 11 PPR × 270 × 4 倍频 = **11880 counts/轮转**；
- 两片 L298N，四轮独立：左 A/B=LF/LR，右 A/B=RF/RR；
- PWM 20 kHz，最大占空比 **70%**；
- 控制周期 **50 Hz（20 ms）**；
- 无 IMU，纯轮式里程计；

### 仍需实车确认（详见 §8）

1. 四轮编码器实际方向符号（TIM2/3/4/8 已配置为硬件四倍频）；
2. USART2/HC-05 真实链路联调与手机 App 连续发送（串口 v2 协议已实现，待实机回环）；
3. L298N 实测电流/温升与电池压降；
4. 有效轮径、轮心偏移、装车后的车体原点；
5. 短路制动的制动电流/温升是否可接受。

## 6. 文件

| 文件 | 作用 |
|---|---|
| `kinematics.py` | 几何、逆解/正解、饱和 |
| `motor.py` | JGB37-520 RPM/duty/编码器换算 |
| `controller.py` | 车体限幅、加速度限制 |
| `odometry.py` | 轮位移/编码器里程计 |
| `hal.py` | L298N 逻辑映射（无 GPIO） |
| `demo.py` | 命令行演示 |
| `../tests/test_chassis.py`（即 `real/tests/test_chassis.py`） | host 测试 |

## 7. STM32F407 底层实现

同一套公式的 C 版本在 `../stm32f407/Core/Src/chassis_control.c`（逆解/正解、速度 PI、里程计、限幅）
和 `uart_protocol.c`（USART2 串口 v2）；完整工程、引脚表、构建与实车说明见
`../stm32f407/README.md` 与 `../stm32f407/硬件安装与实车测试说明.md`。


## 8. 待定项与当前假设（后续修改清单）

### 待定项

| 编号 | 待定项 | 当前处理 | 影响 |
|---|---|---|---|
| TBD-01 | TIM8 编码器 PC6/PC7（已确认） | 已按 CubeMX TIM8 配置 | 实车复核 TIM8 编码器模式/引脚 |
| TBD-02 | PB4(TIM3_CH1) 与 JTAG 的冲突 | 已确认只用 SWD/关闭 JTAG | 调试器设置需保持；否则 LR 编码器不可用 |
| TBD-03 | 四轮编码器方向 | `CHASSIS_ENC_*_SIGN` 暂全 +1 | 前进时某轮 ticks 减少，改 -1 或对调黄绿线 |
| TBD-04 | 串口/遥控真实链路 | USART2 PA2/PA3 9600 8N1 + v2 帧协议已实现；100ms 超时制动 | 需 USB-TTL/HC-05 实机回环；电平/接线需复核 |
| TBD-05 | L298N 实测堵转/运行电流、电池压降 | 先限 70% 占空比 | 超 2 A/桥可能过热；建议 TB6612/DRV8871/BTS7960 |
| TBD-06 | 有效轮径/轮心偏移/车体原点 | 轮径 100 mm；偏移 0 | 影响绝对速度/里程计；实车量准后改 `real/stm32f407/Core/Inc/chassis_config.h`（C 侧）与 `real/config/chassis.yaml` |
| TBD-08 | 短路制动电流/温升 | 急停/失联/`S` 命令默认短路制动（固件 `Chassis_EmergencyStop()` / 100 ms 超时） | 频繁急停可能过热，需实测 |
| TBD-09 | 控制指令来源/协议 | 已定稿 v2 帧：V/P/S/MV/W；`MV` mm/s、mrad/s；W 轮序 FL,FR,RL,RR | 手机端 App 在 9600 8N1 下建议按 ≤20Hz 流式发送（W 帧更长，不要用 50Hz）；旧 M/F/B/L/R 不支持 |
| TBD-10 | IMU | 当前未安装，`has_yaw=0` | 纯轮式 yaw 会漂移，后续加 IMU 再融合 |

### 当前假设

1. 只有四个麦轮接地驱动；`GunLunMaDaZhiJia_1/2` 按非驱动机构处理，不参与里程计。
2. 麦轮为 X 型、45° 辊子、左右镜像。
3. 车体原点取四轮支架几何中心；轮心相对支架原点偏移为 0。
4. 100 mm 为有效滚动直径（半径 50 mm），忽略负载压缩。
5. 37 r/min 为输出轴空载转速，直接驱动轮，传动比 1.0。
6. 11880 counts/轮转为准确值，四倍频无丢计数。
7. 最大占空比 70%，控制周期 50 Hz；无 IMU。
8. 两片 L298N 均按四轮独立接线：左 LF/LR、右 RF/RR，PWM 全部为 TIM1 CH1..CH4。
9. 车辆按人工驾驶设计，不做场地外廓/中央高地/坡道路径约束。
10. 串口 v2 帧协议、100ms 失联超时已实现；手机 App 与真实 HC-05 链路需实车确认。

## 9. 最终 STM32F407 接线（实际装车逐项核对）

完整工程与构建说明见 [`../stm32f407/README.md`](../stm32f407/README.md)。

### PWM（TIM1，20 kHz，最大 70%）

| 轮 | PWM | 方向 IN1 | 方向 IN2 |
|---|---|---|---|
| LF 左前 | PA8 / TIM1_CH1 | PB0 | PB1 |
| LR 左后 | PA9 / TIM1_CH2 | PB2 | PB12 |
| RF 右前 | PA10 / TIM1_CH3 | PC0 | PC1 |
| RR 右后 | PA11 / TIM1_CH4 | PC2 | PC3 |

### 编码器（硬件四倍频，11880 counts/轮转）

| 轮 | 定时器 | A/B |
|---|---|---|
| LF | TIM2 | PA0 / PA1 |
| LR | TIM3 | PB4 / PB5（PB4=NJTRST，必须 SWD） |
| RF | TIM4 | PB6 / PB7 |
| RR | TIM8 | PC6 / PC7 |

### 控制周期

- TIM6：50 Hz（PSC=8399、ARR=199 @ 84 MHz 定时器时钟）；
- `TIM6_DAC_IRQHandler` → `HAL_TIM_PeriodElapsedCallback` → `Chassis` 50 Hz 控制；
- 急停/失联：短路制动（ENA=100% 高、IN1=IN2=0）；
- UART/遥控接收已在 `Core/Src/uart_protocol.c` 实现（USART2 PA2/PA3、v2 帧协议；见 §10）；`Chassis_SetBodyVelocity()` 为协议解析后的控制入口。

## 10. 串口遥控与松手停车（v2 定稿）

- 当前 STM32 工程已实现 **USART2 PA2=TX / PA3=RX，9600 8N1**；
- 帧格式：`$LEN,PAYLOAD*CRC8\r\n`；`LEN`=PAYLOAD ASCII 字节数；CRC8-CCITT(poly 0x07, init 0) 只覆盖 PAYLOAD；回复也带帧；
- 命令：`V`、`P`、`S`、`MV,<vx>,<vy>,<wz_mrad>`、`W,<FL>,<FR>,<RL>,<RR>`；
- `W` 轮序统一 `FL,FR,RL,RR`，旧协议 `1=LF,2=LR,3=RF,4=RR` 废弃；
- 上位机在 9600 8N1 下建议约 20 Hz（≤20 Hz；W 帧更长，不要用 50 Hz）发送 `MV/W`；松手发 `MV,0,0,0` 或 `S`；100 ms 无命令自动短路制动；
- 不再使用旧 `M/F/B/L/R`；
- 接线、CRC 示例、主机脚本与烧录/实车测试见 `../stm32f407/硬件安装与实车测试说明.md`。
