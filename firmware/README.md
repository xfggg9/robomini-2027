# firmware · STM32F407 下位机（历史入口）

本目录只保留早期范围说明。**当前麦轮底盘控制工程已移动到：**

```text
real/stm32f407/          # CubeMX 工程 + 用户代码 + CMake
real/stm32f407/README.md # 引脚、代码结构、串口 v2
real/stm32f407/硬件安装与实车测试说明.md
real/stm32f407/firmware/ # robomini.hex/.bin/.elf
```

历史背景：中期前此目录曾暂缓下位机，旧车轮/机械臂模板已删除；相关分析记录在
`docs/45-下位机算法暂缓说明.md`。当前 `real` 分支只实现四轮麦轮手动底盘
（PWM、编码器、速度 PI、UART 遥控、松手停车），机械臂和实车云台/发射仍未实现。
