/** @file mecanum.h  四轮 X 型麦轮运动学（无 HAL 依赖）。 */
#ifndef MECANUM_H
#define MECANUM_H

#include <stdint.h>
#include "chassis_math.h"

typedef struct {
    float lf;  /* 左前轮缘线速度 m/s，正=前进 */
    float rf;  /* 右前 */
    float lr;  /* 左后 */
    float rr;  /* 右后 */
} WheelSpeed;

typedef struct {
    float vx;  /* 前 m/s */
    float vy;  /* 左 m/s */
    float wz;  /* 逆时针 rad/s */
} BodySpeed;

typedef struct {
    WheelSpeed wheel;      /* 饱和后的轮缘线速度 */
    WheelSpeed duty;       /* 有符号占空比，范围 ±CHASSIS_MAX_DUTY */
    float saturation_scale;/* 1.0=未饱和 */
    uint8_t saturated;
} MecanumCommand;

void mecanum_inverse(float vx, float vy, float wz, WheelSpeed *out);
void mecanum_forward(const WheelSpeed *in, BodySpeed *out);
void mecanum_solve(float vx, float vy, float wz, MecanumCommand *out);
float mecanum_wheel_to_duty(float wheel_mps);
float mecanum_duty_to_wheel(float duty);

#endif /* MECANUM_H */
