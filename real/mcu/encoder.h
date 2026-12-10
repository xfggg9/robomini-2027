/** @file encoder.h  STM32F407 定时器编码器读取（HAL）。 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "chassis_math.h"

typedef struct {
    TIM_HandleTypeDef *htim;
    uint16_t prev;
    int8_t sign;
} WheelEncoder;

void encoder_init_all(void);
/** 读取四轮增量（已乘符号；正=前进），顺序 LF/RF/LR/RR。 */
void encoder_read_all(int32_t delta_counts[4]);

#endif /* ENCODER_H */
