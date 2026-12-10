#include "encoder.h"
#include "chassis_config.h"

static WheelEncoder enc_lf, enc_lr, enc_rf, enc_rr;

static void enc_init_one(WheelEncoder *e, TIM_HandleTypeDef *htim, int8_t sign)
{
    e->htim = htim;
    e->sign = sign;
    e->prev = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
}

static int16_t enc_delta(WheelEncoder *e)
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(e->htim);
    int16_t d = (int16_t)(now - e->prev);
    e->prev = now;
    return (int16_t)(d * e->sign);
}

void encoder_init_all(void)
{
    /* LF/LR/RF 按用户映射；RR 最终使用 TIM9 PE5/PE6，避开 PA0/PA1 冲突 */
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL); /* LF PA0/PA1 */
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); /* LR PB4/PB5 */
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); /* RF PB6/PB7 */
    HAL_TIM_Encoder_Start(&htim9, TIM_CHANNEL_ALL); /* RR PE5/PE6 */
    enc_init_one(&enc_lf, &htim2, CHASSIS_ENC_LF_SIGN);
    enc_init_one(&enc_lr, &htim3, CHASSIS_ENC_LR_SIGN);
    enc_init_one(&enc_rf, &htim4, CHASSIS_ENC_RF_SIGN);
    enc_init_one(&enc_rr, &htim9, CHASSIS_ENC_RR_SIGN);
}

void encoder_read_all(int32_t delta_counts[4])
{
    delta_counts[0] = enc_delta(&enc_lf);
    delta_counts[1] = enc_delta(&enc_rf);
    delta_counts[2] = enc_delta(&enc_lr);
    delta_counts[3] = enc_delta(&enc_rr);
}
