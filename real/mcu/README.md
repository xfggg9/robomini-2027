# STM32F407 底层控制与里程计（现实路径麦轮）

本目录是 **STM32F407 + 2×L298N + 4×JGB37-520** 的底层实现模板，所有几何/电机参数
与 `real/chassis/` 的 Python 算法一致。**当前仍是模板，必须按最终装车接线改宏并复核。**

## 1. 已确认硬件

| 项 | 值 |
|---|---|
| 电机 | JGB37-520，12 V，输出 37 r/min |
| 减速比 | 1:270 |
| 编码器 | AB 双相霍尔，11 PPR（电机轴），STM32 硬件 4 倍频 |
| counts/轮转 | 11 × 270 × 4 = **11880** |
| 轮径 | **100 mm**（轮网格待补，直径已确认） |
| 麦轮布局 | X 型、左/右镜像 |
| 轮距/轴距 | 0.206 m / 0.200 m（URDF 轮马达支架原点） |
| 驱动 | 2×L298N，PWM 20 kHz，最大占空比 80% |
| 控制周期 | 建议 1 kHz（示例 `main_example.c`） |

## 2. 当前接线表（实际装车时逐项打勾）

| 信号 | 引脚 | 说明 |
|---|---|---|
| LF 编码器 A/B | PA0 / PA1（TIM2_CH1/CH2） | 编码器模式 |
| LR 编码器 A/B | PB4 / PB5（TIM3_CH1/CH2） | **PB4=NJTRST，必须 SWD/关 JTAG** |
| RF 编码器 A/B | PB6 / PB7（TIM4_CH1/CH2） | 编码器模式 |
| RR 编码器 A/B | **PH10 / PH11（TIM5_CH1/CH2）** | 原 PA0/PA1 与 TIM2 冲突，已改 |
| 左 L298N ENA | PA8（TIM1_CH1） | 20 kHz PWM |
| 左 L298N IN1/IN2 | PB0 / PB1 | H 桥方向 |
| 右 L298N ENA | PA9（TIM1_CH2） | 20 kHz PWM |
| 右 L298N IN1/IN2 | PC0 / PC1 | H 桥方向 |
| 左 L298N OUT1/OUT2 | LF + LR 并联 | **当前临时并控** |
| 右 L298N OUT1/OUT2 | RF + RR 并联 | **当前临时并控** |
| 急停 | **TBD** | 未给引脚/电平；代码有 `l298n_estop`/`l298n_brake` |

### 当前接线的两个问题

1. **不是真正四轮麦轮**：同侧两电机并联、每片只用一路 H 桥，四轮不能独立分配速度；
   代码 `CHASSIS_DRIVE_MODE=0` 只能把左右目标速度各自取平均，**无法横移/原地斜移**。
2. **电流风险**：L298N 单桥标称 2 A；JGB37-520 堵转电流通常明显大于 2 A，
   两电机并联更会翻倍。请实测堵转/运行电流；若超限，建议换 TB6612/DRV8871/BTS7960
   或至少每片只用一路并加保险/限流，**不要长期堵转**。

### 推荐改法：四轮独立

每片 L298N 的 A/B 两路分别驱动前后轮：

| 左板 | 引脚建议 | 右板 | 引脚建议 |
|---|---|---|---|
| ENA → LF | PA8 (TIM1_CH1) | ENA → RF | PA9 (TIM1_CH2) |
| IN1/IN2 → LF | PB0/PB1 | IN1/IN2 → RF | PC0/PC1 |
| ENB → LR | PC6 (TIM8_CH1) TBD | ENB → RR | PC7 (TIM8_CH2) TBD |
| IN3/IN4 → LR | PD0/PD1 TBD | IN3/IN4 → RR | PD2/PD3 TBD |

> `PC6/PC7/PD0..PD3` 是**建议模板**，实际以板子可用引脚为准；改线后
> `chassis_config.h` 的宏同步改，并切换 `CHASSIS_DRIVE_MODE_FOUR_WHEEL`。
> 四轮独立后，`l298n_set_wheel_duties()` 才真正按 LF/RF/LR/RR 输出。

## 3. 急停/刹车语义（重要）

L298N 真值表：

- `ENA=0` + IN 任意：输出高阻，电机**滑行**（不是短路制动）；
- `ENA=1` + `IN1=IN2=0`：两下桥导通，电机**短路制动**。

因此：

- `l298n_estop()`：PWM=0、IN1=IN2=0 → 失能/滑行，作为**失联/故障安全**；
- `l298n_brake()`：ENA=100% 高、IN1=IN2=0 → **短路制动**；
- 用户原描述“ENA 拉低 + IN 低 = 短路制动”不准确；需要制动时用 `l298n_brake()`，
  但请确认电机/驱动器能承受制动电流。

## 4. 编码器/里程计

- `encoder.c` 用 16 位增量差 `(int16_t)(now - prev)`，处理 TIM 计数回绕；
- 11880 counts/轮转；`encoder_read_all()` 顺序 **LF/RF/LR/RR**，已乘方向符号；
- `odometry.c` 用四轮位移做正解，再按车体 yaw 旋转积分；
- **无陀螺时** `has_yaw=0`，用轮速积分航向，会累积误差；
  有 IMU 时传 `yaw_measured` + `has_yaw=1`，用陀螺航向并只取轮速平移；
- 编码器方向 `CHASSIS_ENC_*_SIGN` 在 `chassis_math.h`；实车前进时若某轮 ticks 减少，
  把对应符号改 -1，或对调黄绿线；
- 四轮编码器 16 位计数（TIM2/3/4/5）在 1 kHz 下每周期最多约 37rpm×11880/60≈7330 counts/s
  → 7 counts/ms，不会溢出 16 位；若控制周期更慢需检查。

## 5. 文件

| 文件 | 内容 |
|---|---|
| `chassis_math.h` | 几何/电机/编码器常量（纯数学） |
| `mecanum.c/h` | ±1 逆解、正解、轮级饱和、duty |
| `odometry.c/h` | 轮位移/计数里程计 |
| `encoder.c/h` | TIM 编码器读取 |
| `l298n.c/h` | PWM/IN 输出、并控/四轮模式、estop/brake |
| `chassis_control.c/h` | 限幅/加速度/周期控制入口 |
| `chassis_config.h` | 引脚/模式/TBD 宏（改线只改这里 + CubeMX） |
| `main_example.c` | CubeMX 接入示例 |
| `tests/test_core.c` | host 纯算法测试 |
| `tests/Makefile` | `make run` |

## 6. host 测试

```bash
cd real/mcu/tests
make run          # gcc，无需 STM32 HAL
```

覆盖：±1 绝对尺度、纯 vy/wz、逆解/正解、饱和、11880 编码器里程计。

## 7. 还需要确认/补充

1. RR 编码器最终用 **PH10/PH11** 还是 **TIM9 PE5/PE6**；板子是否引出。
2. PB4（TIM3_CH1）是否可放弃 JTAG、只用 SWD；否则换 TIM3 重映射或换定时器。
3. 是否改四轮独立接线；若改，第二路 ENB/IN3/IN4 的最终引脚（当前 PC6/PC7/PD0..PD3 仅建议）。
4. 急停输入引脚/有效电平、硬件看门狗、失联检测；控制周期最终值。
5. 四轮编码器方向实测符号；IMU 型号/安装方向（用于 yaw）。
6. JGB37-520 实测堵转/额定电流、电池电压/电流能力；L298N 是否满足。
