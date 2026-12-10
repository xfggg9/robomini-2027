#include "l298n.h"
#include <math.h>

typedef struct {
    TIM_HandleTypeDef *pwm_tim;
    uint32_t pwm_channel;
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
} L298NChannel;

static const L298NChannel ch_lf = {
    L298N_L_A_TIM, L298N_L_A_CHANNEL, L298N_L_A_IN1_PORT, L298N_L_A_IN1_PIN,
    L298N_L_A_IN2_PORT, L298N_L_A_IN2_PIN
};
static const L298NChannel ch_rf = {
    L298N_R_A_TIM, L298N_R_A_CHANNEL, L298N_R_A_IN1_PORT, L298N_R_A_IN1_PIN,
    L298N_R_A_IN2_PORT, L298N_R_A_IN2_PIN
};
#if CHASSIS_DRIVE_MODE == CHASSIS_DRIVE_MODE_FOUR_WHEEL
static const L298NChannel ch_lr = {
    L298N_L_B_TIM, L298N_L_B_CHANNEL, L298N_L_B_IN1_PORT, L298N_L_B_IN1_PIN,
    L298N_L_B_IN2_PORT, L298N_L_B_IN2_PIN
};
static const L298NChannel ch_rr = {
    L298N_R_B_TIM, L298N_R_B_CHANNEL, L298N_R_B_IN1_PORT, L298N_R_B_IN1_PIN,
    L298N_R_B_IN2_PORT, L298N_R_B_IN2_PIN
};
#endif

static void channel_set(const L298NChannel *ch, float duty)
{
    float mag = fabsf(duty);
    uint32_t compare;
    if (mag < CHASSIS_L298N_DEADBAND) {
        HAL_GPIO_WritePin(ch->in1_port, ch->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(ch->in2_port, ch->in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(ch->pwm_tim, ch->pwm_channel, 0);
        return;
    }
    if (mag > CHASSIS_MAX_DUTY) mag = CHASSIS_MAX_DUTY;
    if (duty > 0.0f) {
        HAL_GPIO_WritePin(ch->in1_port, ch->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(ch->in2_port, ch->in2_pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(ch->in1_port, ch->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(ch->in2_port, ch->in2_pin, GPIO_PIN_SET);
    }
    compare = (uint32_t)(mag * ((float)CHASSIS_PWM_ARR + 1.0f));
    __HAL_TIM_SET_COMPARE(ch->pwm_tim, ch->pwm_channel, compare);
}

static void channel_off(const L298NChannel *ch)
{
    HAL_GPIO_WritePin(ch->in1_port, ch->in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ch->in2_port, ch->in2_pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(ch->pwm_tim, ch->pwm_channel, 0);
}

static void channel_brake(const L298NChannel *ch)
{
    HAL_GPIO_WritePin(ch->in1_port, ch->in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ch->in2_port, ch->in2_pin, GPIO_PIN_RESET);
    /* ENA=100% 高，两个 IN 低：L298N 两下桥导通，短路制动 */
    __HAL_TIM_SET_COMPARE(ch->pwm_tim, ch->pwm_channel, CHASSIS_PWM_ARR);
}

void l298n_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); /* PA8 ENA left */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2); /* PA9 ENA right */
#if CHASSIS_DRIVE_MODE == CHASSIS_DRIVE_MODE_FOUR_WHEEL
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1); /* PC6 ENB left */
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2); /* PC7 ENB right */
    channel_off(&ch_lr);
    channel_off(&ch_rr);
#endif
    channel_off(&ch_lf);
    channel_off(&ch_rf);
}

void l298n_set_wheel_duties(const float duty[4])
{
#if CHASSIS_DRIVE_MODE == CHASSIS_DRIVE_MODE_FOUR_WHEEL
    channel_set(&ch_lf, duty[0]);
    channel_set(&ch_rf, duty[1]);
    channel_set(&ch_lr, duty[2]);
    channel_set(&ch_rr, duty[3]);
#else
    /* 兼容旧并控接线：同侧两电机并联，只能给左右一个 duty。
     * 默认已切换四轮独立；此分支仅用于临时回退。 */
    float left = 0.5f * (duty[0] + duty[2]);
    float right = 0.5f * (duty[1] + duty[3]);
    channel_set(&ch_lf, left);
    channel_set(&ch_rf, right);
#endif
}

void l298n_estop(void)
{
    /* 用户确认：急停采用短路制动，立即抱死 */
    l298n_brake();
}

void l298n_disable(void)
{
    channel_off(&ch_lf);
    channel_off(&ch_rf);
#if CHASSIS_DRIVE_MODE == CHASSIS_DRIVE_MODE_FOUR_WHEEL
    channel_off(&ch_lr);
    channel_off(&ch_rr);
#endif
}

void l298n_brake(void)
{
    channel_brake(&ch_lf);
    channel_brake(&ch_rf);
#if CHASSIS_DRIVE_MODE == CHASSIS_DRIVE_MODE_FOUR_WHEEL
    channel_brake(&ch_lr);
    channel_brake(&ch_rr);
#endif
}
