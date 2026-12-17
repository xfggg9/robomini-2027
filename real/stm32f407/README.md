# STM32F407 麦轮控制工程（CubeMX 生成 + 用户代码）

本目录是仓库内 STM32F407 麦轮工程的**唯一发布副本**，可直接用 CMake 构建并烧录。
现成固件见本目录 `firmware/`（含 `SHA256SUMS`）；硬件安装/测试步骤见 `硬件安装与实车测试说明.md`。

## 1. 最终引脚表（已按用户确认）

### 四路 PWM（TIM1，20 kHz）

| 轮 | PWM | TIM1 通道 | 方向 IN1 | 方向 IN2 |
|---|---|---|---|---|
| LF 左前 | PA8 | CH1 | PB0 | PB1 |
| LR 左后 | PA9 | CH2 | PB2 | PB12 |
| RF 右前 | PA10 | CH3 | PC0 | PC1 |
| RR 右后 | PA11 | CH4 | PC2 | PC3 |

### 四路编码器（硬件四倍频，11880 counts/轮转）

| 轮 | 定时器 | 引脚 |
|---|---|---|
| LF | TIM2 | PA0 / PA1 |
| LR | TIM3 | PB4 / PB5（PB4=NJTRST，必须 SWD/关闭 JTAG） |
| RF | TIM4 | PB6 / PB7 |
| RR | TIM8 | PC6 / PC7 |

### 控制周期

- TIM6：PSC=8399、ARR=199，APB1 定时器 84 MHz → **50 Hz**；
- 中断：`TIM6_DAC_IRQHandler` → `HAL_TIM_IRQHandler(&htim6)` →
  `HAL_TIM_PeriodElapsedCallback` → 50 Hz 控制体（`Core/Src/chassis_control.c`）。

## 2. 代码结构

| 文件 | 作用 |
|---|---|
| `Core/Inc/chassis_config.h` | 几何/电机/编码器常量、PID 初值、引脚宏 |
| `Core/Inc/chassis_control.h` | 控制/里程计 API |
| `Core/Src/chassis_control.c` | 编码器读取、逆解、轮级饱和、50 Hz PID、L298N、里程计、TIM6 回调 |
| `Core/Src/main.c` | `Chassis_Init()` 接入（USER CODE 2） |
| `Core/Src/tim.c` | TIM1 PWM、TIM2/3/4/8 编码器、TIM6 50 Hz 配置 |
| `Core/Src/gpio.c` | 8 路方向 GPIO（PB0/1/2/12、PC0/1/2/3） |
| `Core/Src/stm32f4xx_it.c` | TIM6 IRQ 入口、USART2 IRQ |
| `Core/Src/uart_protocol.c` | USART2 PA2/PA3、9600、v2 帧协议、MV/W/S/P/V |
| `Core/Inc/uart_protocol.h` | 串口 API/`huart2` |

## 3. 重要修正（原 CubeMX 生成代码与最终引脚不一致）

1. **TIM3 原生成 PA6/PA7，已改 PB4/PB5**；
2. **TIM4 原生成 PD12/PD13，已改 PB6/PB7**；
3. **编码器模式原为 TI1（x2），已改 TI12（x4）**，否则 11880 counts/rev 会差一倍；
4. `.ioc` 的 `functionlistsort` 原残留 `TIM5`，已校正为 TIM4/TIM8；
5. PB4 是 NJTRST，只使用 SWD；
6. **PA11=TIM1_CH4 与 USB OTG FS 复用**：当前未启用 USB；以后启用 USB 时需改 PWM 通道/引脚；
7. **UART 已在用户代码中直接初始化**（USART2 PA2/PA3，9600 8N1），不是由 CubeMX 生成的 `usart.c`；如果以后重新生成 CubeMX，需在 GUI 里补 USART2 配置，否则会被覆盖。

## 4. 控制算法

- 车体速度 → 四轮：
  ```
  v_LF = vx - vy - k*wz
  v_RF = vx + vy + k*wz
  v_LR = vx + vy - k*wz
  v_RR = vx - vy + k*wz
  k = 0.203 m
  ```
- 轮速超限：四轮**同比例缩放**；
- 轮速反馈：编码器计数差 / 11880 × π×0.1 / 0.02 s；
- 每轮独立 PID → 有符号 duty；
- PWM 上限 **70%**（`CHASSIS_MAX_DUTY`）；
- 编码器方向 `CHASSIS_ENC_*_SIGN` 实车标定；
- 无 IMU：yaw 由四轮正解积分；里程计 `Chassis_GetPose()`；
- 命令超时 **100 ms** / 急停：**短路制动**（ENA/ENB 高、IN1=IN2=0）；
- 速度环：**每轮 PI（Kp=3.0, Ki=10.0, Kd=0.0，初值 TBD）** + 积分限幅/抗饱和；
- 无 IMU：yaw 由四轮正解积分，会漂移。

## 5. 串口协议与接线（v2 定稿）

- 物理层：**USART2，PA2=TX，PA3=RX，9600 8N1**，3.3 V TTL，无流控；
- 电平：HC-05 逻辑 3.3 V；USB-TTL 请跳线到 **3.3 V**；若只有 5 V TTL，TX→PA3 用 1k/2k 分压、PA2→RX 用 3.3 V 电平转换（PA2/PA3 本身 5 V tolerant，但 HC-05 RX 不是）；
- 连接：HC-05/USB-TTL 的 TX→PA3，RX←PA2，GND 共地；
- 帧格式（推荐，且回复也带帧）：
  ```text
  $<LEN>,<PAYLOAD>*<CRC8HEX>\r\n
  ```
  - `$` 帧头；
  - `LEN` = PAYLOAD 的 ASCII 字节数（十进制，1..64）；
  - `PAYLOAD` = 大写 ASCII `CMD[,arg...]`，不含 `*`/CR/LF；
  - `CRC8` = CRC-8/CCITT（poly 0x07，init 0x00），只覆盖 PAYLOAD，2 位大写十六进制；
  - 示例：`$10,MV,136,0,0*9F`、`$1,S*BE`、`$1,V*A5`、`$17,W,200,200,200,200*3D`。
- 命令（v2 统一约定）：
  - `V` → `RC-CAR V2.0`
  - `P` → `PONG`
  - `S` → `OK STOP`（短路制动）
  - `MV,<vx>,<vy>,<wz_mrad>` → `OK MV`（vx/vy mm/s，wz mrad/s；**无 ms 字段**）
  - `W,<wFL>,<wFR>,<wRL>,<wRR>` → `OK W`（-1000..1000；**统一轮序 FL,FR,RL,RR**）
- **W 轮序冲突已统一**：旧协议文档中 `1=LF,2=LR,3=RF,4=RR` 已废弃；v2 一律 `FL,FR,RL,RR`，与固件轮序（`Core/Inc/chassis_control.h` 的 `WHEEL_LF/RF/LR/RR` 与 `Core/Src/uart_protocol.c` 的 W 解析）一致。
- v2 不支持旧 `M/F/B/L/R`；`MV` 命令在 9600 8N1 下建议 **≤20 Hz** 持续发送（MV 帧约 19 B；W 帧更长，不要用 50 Hz），松手发 `MV,0,0,0` 或 `S`；100 ms 无命令固件自动短路制动。
- 兼容：无 `$` 的旧行仍可临时解析，但回复为无帧格式；最终上位机请用 v2 帧。
- 主机测试脚本：`tools/uart_control.py`（需 `pyserial`；`--repeat` 仅对 `--mv` 生效，按 `--rate` 固定周期发送，建议 ≤20 Hz）。

## 6. 构建

```bash
cd real/stm32f407
cmake --preset Debug
cmake --build --preset Debug -j4
# 产物 build/Debug/robomini.elf
```

需要 `arm-none-eabi-gcc`、cmake、ninja。

## 7. 待确认/待接入

- PID 需实车整定（当前 3/10/0 只是初值）；
- 串口协议 v2 已实现 `MV/W/S/V/P`，需要用上位机按帧协议联调；
- L298N 电流/温升、70% 占空比是否足够；
- 编码器方向符号；
- 轮心偏移当前按 0；
- PA11/ USB 复用、PB4 JTAG 约束；
- 板子实际丝印与接线复核。
