/**
 * @file main_example.c
 * @brief CubeMX main.c 的接入示例（不参与 host 测试）。
 *
 * CubeMX 需要：
 *  - TIM1 CH1/CH2 PWM 20 kHz（PA8/PA9），TIM8 CH1/CH2（四轮独立模式 PC6/PC7）
 *  - TIM2/3/4/5 Encoder Mode（RR 建议 PH10/PH11，见 chassis_config.h）
 *  - PB0/PB1、PC0/PC1（及独立模式 PD0..PD3）GPIO 输出
 *  - 1 kHz 控制周期；上电先 chassis_init()，失联/急停调用 chassis_emergency_stop()
 */
#include "main.h"
#include "chassis_control.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim8;

static Chassis g_chassis;

void app_chassis_init(void)
{
    chassis_init(&g_chassis);
}

/* 1 kHz 示例；vx/vy/wz 来自遥控/上位机，yaw 来自 IMU（无则 has_yaw=0） */
void app_chassis_task(float vx, float vy, float wz, float yaw, uint8_t has_yaw)
{
    chassis_step(&g_chassis, vx, vy, wz, 0.001f, yaw, has_yaw);
}
