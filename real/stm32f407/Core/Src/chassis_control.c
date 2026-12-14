/**
 * @file chassis_control.c
 * @brief 四轮麦轮：50 Hz 编码器速度闭环 + 逆解 + L298N + 轮式里程计。
 *
 * 控制链：
 *   串口/遥控 -> Chassis_SetBodyVelocity(vx,vy,wz)
 *   TIM6 50 Hz -> 读编码器 -> 轮速 -> 目标轮速 -> 每轮 PID -> PWM/方向
 *             -> 轮速正解 -> 里程计 -> Chassis_GetPose()
 *
 * 当前无 IMU：yaw 由四轮差速正解积分，长期会漂移。
 */
#include "chassis_control.h"
#include "tim.h"
#include <math.h>
#include <string.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_meas;
    float out;
} WheelPID;

typedef struct {
    TIM_HandleTypeDef *htim;
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    uint32_t pwm_channel;
} MotorOut;

static MotorOut g_motor[4] = {
    {CHASSIS_MOTOR_LF_TIM, CHASSIS_MOTOR_LF_IN1_PORT, CHASSIS_MOTOR_LF_IN1_PIN,
     CHASSIS_MOTOR_LF_IN2_PORT, CHASSIS_MOTOR_LF_IN2_PIN, CHASSIS_MOTOR_LF_CH},
    {CHASSIS_MOTOR_RF_TIM, CHASSIS_MOTOR_RF_IN1_PORT, CHASSIS_MOTOR_RF_IN1_PIN,
     CHASSIS_MOTOR_RF_IN2_PORT, CHASSIS_MOTOR_RF_IN2_PIN, CHASSIS_MOTOR_RF_CH},
    {CHASSIS_MOTOR_LR_TIM, CHASSIS_MOTOR_LR_IN1_PORT, CHASSIS_MOTOR_LR_IN1_PIN,
     CHASSIS_MOTOR_LR_IN2_PORT, CHASSIS_MOTOR_LR_IN2_PIN, CHASSIS_MOTOR_LR_CH},
    {CHASSIS_MOTOR_RR_TIM, CHASSIS_MOTOR_RR_IN1_PORT, CHASSIS_MOTOR_RR_IN1_PIN,
     CHASSIS_MOTOR_RR_IN2_PORT, CHASSIS_MOTOR_RR_IN2_PIN, CHASSIS_MOTOR_RR_CH},
};

static TIM_HandleTypeDef *g_enc_tim[4] = {
    CHASSIS_ENC_LF_TIM, CHASSIS_ENC_RF_TIM, CHASSIS_ENC_LR_TIM, CHASSIS_ENC_RR_TIM
};
static const int8_t g_enc_sign[4] = {
    CHASSIS_ENC_LF_SIGN, CHASSIS_ENC_RF_SIGN, CHASSIS_ENC_LR_SIGN, CHASSIS_ENC_RR_SIGN
};

static uint16_t g_enc_prev[4];
static WheelPID g_pid[4];
static float g_wheel_mps[4];
static float g_wheel_duty[4];
static volatile float g_target_vx, g_target_vy, g_target_wz;
static volatile uint32_t g_last_cmd_ms;
static volatile uint8_t g_estop;
static volatile uint32_t g_ticks;
static ChassisPose g_pose;

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* 主循环/UART 写目标，TIM6 ISR 读目标；短临界区避免读到半更新组合。 */
static inline uint32_t chassis_irq_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void chassis_irq_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static int16_t encoder_delta(TIM_HandleTypeDef *htim, uint16_t *prev)
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
    int16_t d = (int16_t)(now - *prev);
    *prev = now;
    return d;
}

static void motor_apply(uint8_t i, float duty)
{
    MotorOut *m = &g_motor[i];
    float mag = fabsf(duty);
    uint32_t compare;
    if (mag < CHASSIS_L298N_DEADBAND) {
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(m->htim, m->pwm_channel, 0);
        return;
    }
    mag = clampf(mag, 0.0f, CHASSIS_MAX_DUTY);
    if (duty > 0.0f) {
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
    }
    compare = (uint32_t)(mag * ((float)CHASSIS_PWM_ARR + 1.0f));
    __HAL_TIM_SET_COMPARE(m->htim, m->pwm_channel, compare);
}

static void motor_stop_all(uint8_t brake)
{
    for (uint8_t i = 0; i < 4; ++i) {
        if (brake) {
            HAL_GPIO_WritePin(g_motor[i].in1_port, g_motor[i].in1_pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(g_motor[i].in2_port, g_motor[i].in2_pin, GPIO_PIN_RESET);
            /* ENA=100% 高、IN1=IN2=0：L298N 短路制动 */
            __HAL_TIM_SET_COMPARE(g_motor[i].htim, g_motor[i].pwm_channel, CHASSIS_PWM_ARR);
        } else {
            HAL_GPIO_WritePin(g_motor[i].in1_port, g_motor[i].in1_pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(g_motor[i].in2_port, g_motor[i].in2_pin, GPIO_PIN_RESET);
            __HAL_TIM_SET_COMPARE(g_motor[i].htim, g_motor[i].pwm_channel, 0);
        }
    }
}

static float wheel_pid(WheelPID *p, float target, float measured, float dt)
{
    float err = target - measured;
    float deriv = (measured - p->prev_meas) / dt;
    p->prev_meas = measured;
    p->integral += err * dt;
    if (p->ki > 1e-6f) {
        float ilim = CHASSIS_PID_INTEGRAL_LIMIT / p->ki;
        p->integral = clampf(p->integral, -ilim, ilim);
    }
    p->out = p->kp * err + p->ki * p->integral - p->kd * deriv;
    return clampf(p->out, -CHASSIS_MAX_DUTY, CHASSIS_MAX_DUTY);
}

void Chassis_Init(void)
{
    memset(&g_pid, 0, sizeof(g_pid));
    for (uint8_t i = 0; i < 4; ++i) {
        g_pid[i].kp = CHASSIS_PID_KP;
        g_pid[i].ki = CHASSIS_PID_KI;
        g_pid[i].kd = CHASSIS_PID_KD;
        g_wheel_mps[i] = 0.0f;
        g_wheel_duty[i] = 0.0f;
    }
    g_pose.x = 0.0f;
    g_pose.y = 0.0f;
    g_pose.yaw = 0.0f;
    g_target_vx = g_target_vy = g_target_wz = 0.0f;
    g_last_cmd_ms = HAL_GetTick();
    g_estop = 0;
    g_ticks = 0;

    /* PWM 启动（20 kHz，初始 0） */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    motor_stop_all(0);

    /* 编码器启动并记录初值 */
    for (uint8_t i = 0; i < 4; ++i) {
        HAL_TIM_Encoder_Start(g_enc_tim[i], TIM_CHANNEL_ALL);
        g_enc_prev[i] = (uint16_t)__HAL_TIM_GET_COUNTER(g_enc_tim[i]);
    }

    /* TIM6 50 Hz 控制中断 */
    HAL_TIM_Base_Start_IT(CHASSIS_TIM6);
}

void Chassis_SetBodyVelocity(float vx, float vy, float wz)
{
    uint32_t primask = chassis_irq_lock();
    g_target_vx = clampf(vx, -CHASSIS_MAX_VX_MPS, CHASSIS_MAX_VX_MPS);
    g_target_vy = clampf(vy, -CHASSIS_MAX_VY_MPS, CHASSIS_MAX_VY_MPS);
    g_target_wz = clampf(wz, -CHASSIS_MAX_WZ_RADPS, CHASSIS_MAX_WZ_RADPS);
    g_last_cmd_ms = HAL_GetTick();
    g_estop = 0;
    chassis_irq_unlock(primask);
}

void Chassis_EmergencyStop(void)
{
    uint32_t primask = chassis_irq_lock();
    g_estop = 1;
    g_target_vx = g_target_vy = g_target_wz = 0.0f;
    for (uint8_t i = 0; i < 4; ++i) {
        g_pid[i].integral = 0.0f;
        g_wheel_duty[i] = 0.0f;
    }
    motor_stop_all(1);
    chassis_irq_unlock(primask);
}

void Chassis_ClearEmergencyStop(void)
{
    uint32_t primask = chassis_irq_lock();
    g_estop = 0;
    g_last_cmd_ms = HAL_GetTick();
    chassis_irq_unlock(primask);
}

/* 车体速度 -> 四轮目标线速度（X 型，±1 系数，不乘 cos45） */
static void inverse_kinematics(float vx, float vy, float wz, float out[4])
{
    const float k = CHASSIS_K_M;
    out[WHEEL_LF] = vx - vy - k * wz;
    out[WHEEL_RF] = vx + vy + k * wz;
    out[WHEEL_LR] = vx + vy - k * wz;
    out[WHEEL_RR] = vx - vy + k * wz;
}

static void forward_kinematics(const float w[4], float *vx, float *vy, float *wz)
{
    *vx = 0.25f * (w[WHEEL_LF] + w[WHEEL_RF] + w[WHEEL_LR] + w[WHEEL_RR]);
    *vy = 0.25f * (-w[WHEEL_LF] + w[WHEEL_RF] + w[WHEEL_LR] - w[WHEEL_RR]);
    *wz = (-w[WHEEL_LF] + w[WHEEL_RF] - w[WHEEL_LR] + w[WHEEL_RR]) / (4.0f * CHASSIS_K_M);
}

static void update_odometry(const float wheel_mps[4])
{
    float vx, vy, wz;
    float dtheta, mid, c, s;
    forward_kinematics(wheel_mps, &vx, &vy, &wz);
    dtheta = wz * CHASSIS_DT_S;
    mid = g_pose.yaw + 0.5f * dtheta;
    c = cosf(mid);
    s = sinf(mid);
    g_pose.x += (vx * c - vy * s) * CHASSIS_DT_S;
    g_pose.y += (vx * s + vy * c) * CHASSIS_DT_S;
    g_pose.yaw += dtheta;
    while (g_pose.yaw > 3.14159265f) g_pose.yaw -= 6.28318530f;
    while (g_pose.yaw < -3.14159265f) g_pose.yaw += 6.28318530f;
}

/* TIM6 50 Hz 中断回调（stm32f4xx_it.c 调用 HAL_TIM_IRQHandler(&htim6)） */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM6) return;
    if (g_estop) {
        motor_stop_all(1);
        return;
    }

    /* 1) 编码器 -> 轮速（m/s） */
    const float counts_to_m = CHASSIS_WHEEL_CIRCUMFERENCE_M /
                              CHASSIS_ENCODER_COUNTS_PER_REV;
    for (uint8_t i = 0; i < 4; ++i) {
        int16_t d = encoder_delta(g_enc_tim[i], &g_enc_prev[i]);
        g_wheel_mps[i] = (float)d * counts_to_m / CHASSIS_DT_S * (float)g_enc_sign[i];
    }

    /* 2) 失联/超时 -> 直接短路制动，避免 PID 继续驱动 */
    if ((HAL_GetTick() - g_last_cmd_ms) > CHASSIS_COMMAND_TIMEOUT_MS) {
        g_target_vx = g_target_vy = g_target_wz = 0.0f;
        for (uint8_t i = 0; i < 4; ++i) {
            g_wheel_mps[i] = 0.0f;
            g_wheel_duty[i] = 0.0f;
            g_pid[i].integral = 0.0f;
        }
        motor_stop_all(1);
        g_ticks++;
        return;
    }

    /* 3) 目标车体速度 -> 四轮目标线速度 + 轮级等比饱和 */
    float target_wheel[4];
    inverse_kinematics(g_target_vx, g_target_vy, g_target_wz, target_wheel);
    float peak = 0.0f;
    for (uint8_t i = 0; i < 4; ++i) {
        float a = fabsf(target_wheel[i]);
        if (a > peak) peak = a;
    }
    if (peak > CHASSIS_MAX_WHEEL_MPS) {
        float scale = CHASSIS_MAX_WHEEL_MPS / peak;
        for (uint8_t i = 0; i < 4; ++i) target_wheel[i] *= scale;
    }

    /* 4) 每轮速度 PID -> duty -> L298N */
    for (uint8_t i = 0; i < 4; ++i) {
        g_wheel_duty[i] = wheel_pid(&g_pid[i], target_wheel[i], g_wheel_mps[i], CHASSIS_DT_S);
        motor_apply(i, g_wheel_duty[i]);
    }

    /* 5) 里程计 */
    update_odometry(g_wheel_mps);
    g_ticks++;
}

ChassisPose Chassis_GetPose(void)
{
    uint32_t primask = chassis_irq_lock();
    ChassisPose p = g_pose;
    chassis_irq_unlock(primask);
    return p;
}
void Chassis_GetWheelSpeeds(float out_mps[4])
{
    uint32_t primask = chassis_irq_lock();
    for (uint8_t i = 0; i < 4; ++i) out_mps[i] = g_wheel_mps[i];
    chassis_irq_unlock(primask);
}

void Chassis_GetWheelDuty(float out_duty[4])
{
    uint32_t primask = chassis_irq_lock();
    for (uint8_t i = 0; i < 4; ++i) out_duty[i] = g_wheel_duty[i];
    chassis_irq_unlock(primask);
}
uint32_t Chassis_GetControlTicks(void) { return g_ticks; }
