/** @file l298n.h  L298N 底层 PWM/IN 控制（HAL）。 */
#ifndef L298N_H
#define L298N_H

#include <stdint.h>
#include "chassis_config.h"

void l298n_init(void);
/** duty 顺序 LF/RF/LR/RR，有符号；内部按模式做并控/独立。 */
void l298n_set_wheel_duties(const float duty[4]);
/** 失能急停：PWM=0，IN1=IN2=0（L298N 输出高阻，电机滑行）。 */
void l298n_estop(void);
/** 短路制动：ENA 保持使能，IN1=IN2=0（电机绕组短接）。 */
void l298n_brake(void);

#endif /* L298N_H */
