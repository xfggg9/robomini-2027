/**
 * @file chassis_config.h
 * @brief 麦轮底盘最终引脚/机械/控制参数。
 *
 * 本文件与 CubeMX 引脚表一一对应；改线时只改这里 + CubeMX。
 */
#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

#include "main.h"

/* ---------------- 机械/电机参数 ---------------- */
#define CHASSIS_WHEEL_RADIUS_M        0.050f   /* 100 mm 轮径 */
#define CHASSIS_WHEEL_CIRCUMFERENCE_M (6.283185307f * CHASSIS_WHEEL_RADIUS_M)
#define CHASSIS_WHEELBASE_M           0.200f   /* URDF: x=±0.100 */
#define CHASSIS_TRACK_M               0.206f   /* URDF: z=±0.103 */
#define CHASSIS_K_M                   0.203f   /* (轴距+轮距)/2 */

#define CHASSIS_NOMINAL_RPM           37.0f
#define CHASSIS_TRANSMISSION_RATIO    1.0f
#define CHASSIS_MAX_DUTY              0.70f    /* 先测试 70%，防 L298N 过热 */
#define CHASSIS_PWM_ARR               8399u    /* TIM1 20 kHz @168 MHz */
#define CHASSIS_ENCODER_COUNTS_PER_REV 11880.0f/* 11 PPR × 270 × 4 */
#define CHASSIS_CONTROL_HZ            50.0f
#define CHASSIS_DT_S                  (1.0f / CHASSIS_CONTROL_HZ)
#define CHASSIS_COMMAND_TIMEOUT_MS    100u
#define CHASSIS_L298N_DEADBAND        0.01f

#define CHASSIS_MAX_WHEEL_MPS \
    (CHASSIS_NOMINAL_RPM / 60.0f * CHASSIS_WHEEL_CIRCUMFERENCE_M * \
     CHASSIS_TRANSMISSION_RATIO * CHASSIS_MAX_DUTY)
#define CHASSIS_MAX_VX_MPS            CHASSIS_MAX_WHEEL_MPS
#define CHASSIS_MAX_VY_MPS            CHASSIS_MAX_WHEEL_MPS
#define CHASSIS_MAX_WZ_RADPS          (CHASSIS_MAX_WHEEL_MPS / CHASSIS_K_M)

/* ---------------- 编码器方向（实车标定；前进时计数增加为正） ---------------- */
#define CHASSIS_ENC_LF_SIGN           (+1)
#define CHASSIS_ENC_RF_SIGN           (+1)
#define CHASSIS_ENC_LR_SIGN           (+1)
#define CHASSIS_ENC_RR_SIGN           (+1)

/* ---------------- PID 初值（TBD：实车整定，不是最终值） ---------------- */
#define CHASSIS_PID_KP                3.0f
#define CHASSIS_PID_KI                10.0f
#define CHASSIS_PID_KD                0.0f
#define CHASSIS_PID_INTEGRAL_LIMIT    0.70f

/* ---------------- 轮序：数学/控制数组顺序 LF, RF, LR, RR ---------------- */
/* TIM1 CH1=LF, CH2=LR, CH3=RF, CH4=RR（与用户最终映射一致） */
#define CHASSIS_MOTOR_LF_TIM          (&htim1)
#define CHASSIS_MOTOR_LF_CH           TIM_CHANNEL_1
#define CHASSIS_MOTOR_LF_IN1_PORT     GPIOB
#define CHASSIS_MOTOR_LF_IN1_PIN      GPIO_PIN_0
#define CHASSIS_MOTOR_LF_IN2_PORT     GPIOB
#define CHASSIS_MOTOR_LF_IN2_PIN      GPIO_PIN_1

#define CHASSIS_MOTOR_LR_TIM          (&htim1)
#define CHASSIS_MOTOR_LR_CH           TIM_CHANNEL_2
#define CHASSIS_MOTOR_LR_IN1_PORT     GPIOB
#define CHASSIS_MOTOR_LR_IN1_PIN      GPIO_PIN_2
#define CHASSIS_MOTOR_LR_IN2_PORT     GPIOB
#define CHASSIS_MOTOR_LR_IN2_PIN      GPIO_PIN_12

#define CHASSIS_MOTOR_RF_TIM          (&htim1)
#define CHASSIS_MOTOR_RF_CH           TIM_CHANNEL_3
#define CHASSIS_MOTOR_RF_IN1_PORT     GPIOC
#define CHASSIS_MOTOR_RF_IN1_PIN      GPIO_PIN_0
#define CHASSIS_MOTOR_RF_IN2_PORT     GPIOC
#define CHASSIS_MOTOR_RF_IN2_PIN      GPIO_PIN_1

#define CHASSIS_MOTOR_RR_TIM          (&htim1)
#define CHASSIS_MOTOR_RR_CH           TIM_CHANNEL_4
#define CHASSIS_MOTOR_RR_IN1_PORT     GPIOC
#define CHASSIS_MOTOR_RR_IN1_PIN      GPIO_PIN_2
#define CHASSIS_MOTOR_RR_IN2_PORT     GPIOC
#define CHASSIS_MOTOR_RR_IN2_PIN      GPIO_PIN_3

/* ---------------- 编码器定时器 ---------------- */
#define CHASSIS_ENC_LF_TIM            (&htim2)
#define CHASSIS_ENC_RF_TIM            (&htim4)
#define CHASSIS_ENC_LR_TIM            (&htim3)
#define CHASSIS_ENC_RR_TIM            (&htim8)

/* ---------------- 控制周期 ---------------- */
#define CHASSIS_TIM6                  (&htim6)

#endif /* CHASSIS_CONFIG_H */
