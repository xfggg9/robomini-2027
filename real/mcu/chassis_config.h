/**
 * @file chassis_config.h
 * @brief 当前硬件接线/主控映射（仅 real 分支）。改线后只改这里 + CubeMX。
 *
 * 注意：以下三项是需要实车确认/可能改线的点：
 *  1) RR 编码器最终采用 TIM9_CH1/CH2 = PE5/PE6（避开 TIM2 的 PA0/PA1）。
 *     需要在 CubeMX 中确认 TIM9 的 Encoder Mode 可用；若不可用，回退 TIM5 PH10/PH11。
 *  2) TIM3_CH1 = PB4 是 NJTRST；已确认只用 SWD/关闭 JTAG。
 *  3) 已确认改用四轮独立；CHASSIS_DRIVE_MODE 默认 =1。若临时回到并控，
 *     可显式改为 CHASSIS_DRIVE_MODE_PARALLEL。
 */
#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

#include "main.h"
#include "chassis_math.h"

extern TIM_HandleTypeDef htim1;   /* PWM: 20 kHz */
extern TIM_HandleTypeDef htim2;   /* LF encoder PA0/PA1 */
extern TIM_HandleTypeDef htim3;   /* LR encoder PB4/PB5 */
extern TIM_HandleTypeDef htim4;   /* RF encoder PB6/PB7 */
extern TIM_HandleTypeDef htim9;   /* RR encoder PE5/PE6 (最终确认) */
extern TIM_HandleTypeDef htim8;   /* 四轮独立模式：PC6/PC7 PWM */

#define CHASSIS_DRIVE_MODE_PARALLEL      0
#define CHASSIS_DRIVE_MODE_FOUR_WHEEL    1
#ifndef CHASSIS_DRIVE_MODE
#define CHASSIS_DRIVE_MODE               CHASSIS_DRIVE_MODE_FOUR_WHEEL
#endif

/* ---- 四轮独立：左/右各一片 L298N；A=前轮，B=后轮 ---- */
#define L298N_L_A_TIM                    (&htim1)
#define L298N_L_A_CHANNEL                TIM_CHANNEL_1  /* ENA PA8 */
#define L298N_L_A_IN1_PORT               GPIOB
#define L298N_L_A_IN1_PIN                GPIO_PIN_0
#define L298N_L_A_IN2_PORT               GPIOB
#define L298N_L_A_IN2_PIN                GPIO_PIN_1

#define L298N_R_A_TIM                    (&htim1)
#define L298N_R_A_CHANNEL                TIM_CHANNEL_2  /* ENA PA9 */
#define L298N_R_A_IN1_PORT               GPIOC
#define L298N_R_A_IN1_PIN                GPIO_PIN_0
#define L298N_R_A_IN2_PORT               GPIOC
#define L298N_R_A_IN2_PIN                GPIO_PIN_1

/* ---- 四轮独立模式：每片 L298N 的通道 B 控制后轮（已确认） ----
 * 左板 B：ENB=PC6(TIM8_CH1), IN3=PD0, IN4=PD1  → LR
 * 右板 B：ENB=PC7(TIM8_CH2), IN3=PD2, IN4=PD3  → RR
 */
#define L298N_L_B_TIM                    (&htim8)
#define L298N_L_B_CHANNEL                TIM_CHANNEL_1  /* ENB PC6 */
#define L298N_L_B_IN1_PORT               GPIOD
#define L298N_L_B_IN1_PIN                GPIO_PIN_0
#define L298N_L_B_IN2_PORT               GPIOD
#define L298N_L_B_IN2_PIN                GPIO_PIN_1

#define L298N_R_B_TIM                    (&htim8)
#define L298N_R_B_CHANNEL                TIM_CHANNEL_2  /* ENB PC7 */
#define L298N_R_B_IN1_PORT               GPIOD
#define L298N_R_B_IN1_PIN                GPIO_PIN_2
#define L298N_R_B_IN2_PORT               GPIOD
#define L298N_R_B_IN2_PIN                GPIO_PIN_3

#define CHASSIS_PWM_ARR                  8399u  /* 168 MHz / (8399+1) = 20 kHz */
#define CHASSIS_L298N_DEADBAND           0.01f
#define CHASSIS_FIELD_LIMIT_ENABLE       0      /* 中央高地/起点确认前不启用 */
#define CHASSIS_FIELD_HALF_X_M           2.335f
#define CHASSIS_FIELD_HALF_Y_M           2.085f

#endif /* CHASSIS_CONFIG_H */
