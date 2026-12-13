# STM32F407 控制代码位置

最终完整 CubeMX 工程在 **[`../stm32f407/`](../stm32f407/README.md)**：

- `Core/Src/chassis_control.c`：50 Hz 编码器速度闭环、PID、L298N、里程计；
- `Core/Src/tim.c`：TIM1 20 kHz PWM、TIM2/3/4/8 编码器、TIM6 50 Hz；
- `Core/Src/gpio.c`：8 路方向 GPIO；
- `Core/Inc/chassis_config.h`：最终引脚/几何/参数。

> 旧版 `real/mcu` 通用模板已移除（与最终 CubeMX 引脚/TIM8 不一致），历史版本仍在 Git 旧提交中。

