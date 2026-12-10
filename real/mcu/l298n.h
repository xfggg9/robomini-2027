/** @file l298n.h  L298N 底层 PWM/IN 控制（HAL）。 */
#ifndef L298N_H
#define L298N_H

#include <stdint.h>
#include "chassis_config.h"

void l298n_init(void);
/** duty 顺序 LF/RF/LR/RR，有符号；默认四轮独立，兼容并控回退。 */
void l298n_set_wheel_duties(const float duty[4]);
/** 急停：短路制动（ENA=100%，IN1=IN2=0），立即抱死。 */
void l298n_estop(void);
/** 失能/滑行：PWM=0，IN1=IN2=0（维护/非紧急场景）。 */
void l298n_disable(void);
/** 短路制动：ENA 保持使能，IN1=IN2=0（电机绕组短接）。 */
void l298n_brake(void);

#endif /* L298N_H */
