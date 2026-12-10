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
| 驱动 | 2×L298N，PWM 20 kHz，最大占空比 **70%**（先测试防烧板） |
| 控制周期 | **50 Hz（20 ms）** |

## 2. 当前接线表（实际装车时逐项打勾）

| 信号 | 引脚 | 说明 |
|---|---|---|
| LF 编码器 A/B | PA0 / PA1（TIM2_CH1/CH2） | 编码器模式 |
| LR 编码器 A/B | PB4 / PB5（TIM3_CH1/CH2） | **PB4=NJTRST，必须 SWD/关 JTAG** |
| RF 编码器 A/B | PB6 / PB7（TIM4_CH1/CH2） | 编码器模式 |
| RR 编码器 A/B | **PE5 / PE6（TIM9_CH1/CH2）** | 已确认板子引出；TIM9 需在 CubeMX 选 Encoder Mode |
| 左 L298N ENA | PA8（TIM1_CH1） | 20 kHz PWM |
| 左 L298N IN1/IN2 | PB0 / PB1 | H 桥方向 |
| 右 L298N ENA | PA9（TIM1_CH2） | 20 kHz PWM |
| 右 L298N IN1/IN2 | PC0 / PC1 | H 桥方向 |
| 左 L298N OUT1/OUT2 | LF（通道 A） | 四轮独立 |
| 左 L298N OUT3/OUT4 | LR（通道 B） | ENB PC6、IN3 PD0、IN4 PD1 |
| 右 L298N OUT1/OUT2 | RF（通道 A） | 四轮独立 |
| 右 L298N OUT3/OUT4 | RR（通道 B） | ENB PC7、IN3 PD2、IN4 PD3 |
| 急停 | 串口失联保护 | 无独立急停引脚；失联回调 `chassis_emergency_stop()`（短路制动） |

### 已确认的四轮独立接线

- 每片 L298N 用 A/B 两路，分别驱动同侧前后轮；
- 代码默认 `CHASSIS_DRIVE_MODE=FOUR_WHEEL`；
- 并控分支仅保留作临时回退，不再作为正常配置。

### 电流风险

L298N 单桥标称 2 A；JGB37-520 堵转电流可能超过 2 A。当前按 70% 占空比测试，
仍建议实测堵转/运行电流；若动力不足或发热，换 TB6612/DRV8871/BTS7960，HAL 接口已抽象。

### 四轮独立引脚（已确认）

| 左板 | 引脚 | 右板 | 引脚 |
|---|---|---|---|
| ENA → LF | PA8 (TIM1_CH1) | ENA → RF | PA9 (TIM1_CH2) |
| IN1/IN2 → LF | PB0/PB1 | IN1/IN2 → RF | PC0/PC1 |
| ENB → LR | PC6 (TIM8_CH1) | ENB → RR | PC7 (TIM8_CH2) |
| IN3/IN4 → LR | PD0/PD1 | IN3/IN4 → RR | PD2/PD3 |

> `l298n_set_wheel_duties()` 按 LF/RF/LR/RR 独立输出；改线后只改
> `chassis_config.h` + CubeMX。

## 3. 急停/刹车语义（重要）

L298N 真值表：

- `ENA=0` + IN 任意：输出高阻，电机**滑行**（不是短路制动）；
- `ENA=1` + `IN1=IN2=0`：两下桥导通，电机**短路制动**。

因此：

- `l298n_estop()`：**短路制动**（ENA=100% 高、IN1=IN2=0），用于串口失联/急停；
- `l298n_brake()`：同短路制动；
- `l298n_disable()`：PWM=0、IN1=IN2=0 → 失能/滑行，仅维护用。

## 4. 编码器/里程计

- `encoder.c` 用 16 位增量差 `(int16_t)(now - prev)`，处理 TIM 计数回绕；
- 11880 counts/轮转；`encoder_read_all()` 顺序 **LF/RF/LR/RR**，已乘方向符号；
- `odometry.c` 用四轮位移做正解，再按车体 yaw 旋转积分；
- **无陀螺时** `has_yaw=0`，用轮速积分航向，会累积误差；
  有 IMU 时传 `yaw_measured` + `has_yaw=1`，用陀螺航向并只取轮速平移；
- 编码器方向 `CHASSIS_ENC_*_SIGN` 在 `chassis_math.h`；实车前进时若某轮 ticks 减少，
  把对应符号改 -1，或对调黄绿线；
- 四轮编码器 16 位计数（TIM2/3/4/9）在 50 Hz 下每周期最多约 37rpm×11880/60≈7330 counts/s
  → 约 147 counts/20 ms，不会溢出 16 位。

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

1. RR 编码器最终 **TIM9 PE5/PE6**（已确认）；请在 CubeMX 确认 TIM9 Encoder Mode 可用；
   若不可用，回退 TIM5 PH10/PH11。
2. PB4（TIM3_CH1）：已确认只用 SWD/关闭 JTAG；实车调试器设置需保持。
3. 四轮独立接线已确认：PC6/PD0/PD1 与 PC7/PD2/PD3；实车按表复核。
4. 串口失联检测的协议/超时、硬件看门狗；控制周期已定 50 Hz。
5. 四轮编码器方向实测符号；当前无 IMU，纯轮式里程计 yaw 误差需实测。
6. JGB37-520 实测堵转/额定电流、电池电压/电流能力；L298N 是否满足。
7. 轮心偏移当前按 0 处理；实车量准后改 `chassis_math.h`。
8. 中央高地不可通过/坡道可通行；当前运动层未做路径规划，`CHASSIS_FIELD_LIMIT_ENABLE=0`。
9. 串口失联协议/超时、硬件看门狗；急停由失联保护调用 `chassis_emergency_stop()`。
