/**
 * @file chassis_math.h
 * @brief 纯数学常量（不依赖 HAL），供 host 测试和 STM32 共用。
 *
 * 几何来自第一版装配 URDF 的 DiPan_1 -> LunMaDaZhiJia_3..6 关节原点；
 * 轮径按用户确认的 100 mm；电机为 JGB37-520 12 V、输出 37 r/min；
 * 编码器 11 PPR × 减速比 270 × 4 倍频 = 11880 counts/轮转。
 *
 * 车体坐标：x 前、y 左、z 上。
 */
#ifndef CHASSIS_MATH_H
#define CHASSIS_MATH_H

#define CHASSIS_WHEELBASE_M          0.200f
#define CHASSIS_TRACK_M              0.206f
#define CHASSIS_HALF_WHEELBASE_M     0.100f
#define CHASSIS_HALF_TRACK_M         0.103f
#define CHASSIS_K_M                  0.203f  /* (a+b) */
#define CHASSIS_WHEEL_RADIUS_M       0.050f
#define CHASSIS_WHEEL_DIAMETER_M     0.100f
#define CHASSIS_WHEEL_CIRCUMFERENCE_M (6.283185307f * CHASSIS_WHEEL_RADIUS_M)

#define CHASSIS_NOMINAL_RPM          37.0f
#define CHASSIS_TRANSMISSION_RATIO   1.0f   /* 轮转数/电机输出转数；输出轴直连 */
#define CHASSIS_MAX_DUTY             0.70f  /* L298N 先按 70% 测试，防止堵转烧板 */
#define CHASSIS_PWM_FREQUENCY_HZ     20000.0f
#define CHASSIS_ENCODER_COUNTS_PER_WHEEL_REV 11880.0f

#define CHASSIS_MAX_WHEEL_MPS \
    (CHASSIS_NOMINAL_RPM / 60.0f * CHASSIS_WHEEL_CIRCUMFERENCE_M * \
     CHASSIS_TRANSMISSION_RATIO * CHASSIS_MAX_DUTY)
#define CHASSIS_MAX_VX_MPS           CHASSIS_MAX_WHEEL_MPS
#define CHASSIS_MAX_VY_MPS           CHASSIS_MAX_WHEEL_MPS
#define CHASSIS_MAX_WZ_RADPS         (CHASSIS_MAX_WHEEL_MPS / CHASSIS_K_M)

#define CHASSIS_MAX_ACCEL_MPS2       0.40f
#define CHASSIS_MAX_ALPHA_RADPS2     2.00f
#define CHASSIS_MAX_DECEL_MPS2       0.60f

/* 50 Hz 控制周期；底层串口/遥控失联保护也按此周期检测 */
#define CHASSIS_CONTROL_PERIOD_S     0.020f

/* 编码器：左前/左后/右前/右后；正数=前进方向，具体由 config 的 sign 校准 */
#define CHASSIS_ENC_LF_SIGN          (+1)
#define CHASSIS_ENC_LR_SIGN          (+1)
#define CHASSIS_ENC_RF_SIGN          (+1)
#define CHASSIS_ENC_RR_SIGN          (+1)

#endif /* CHASSIS_MATH_H */
