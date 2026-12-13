/** @file chassis_control.h  四轮麦轮 50 Hz 速度闭环/里程计接口。 */
#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include <stdint.h>
#include "chassis_config.h"

typedef enum {
    WHEEL_LF = 0,
    WHEEL_RF = 1,
    WHEEL_LR = 2,
    WHEEL_RR = 3
} WheelIndex;

typedef struct {
    float x;
    float y;
    float yaw;
} ChassisPose;

void Chassis_Init(void);
/** 从串口/遥控解析后调用；速度单位 m/s、rad/s。 */
void Chassis_SetBodyVelocity(float vx, float vy, float wz);
/** 失联/急停：短路制动并清目标。 */
void Chassis_EmergencyStop(void);
/** 故障清除后可恢复控制。 */
void Chassis_ClearEmergencyStop(void);

ChassisPose Chassis_GetPose(void);
void Chassis_GetWheelSpeeds(float out_mps[4]);
void Chassis_GetWheelDuty(float out_duty[4]);
uint32_t Chassis_GetControlTicks(void);

#endif /* CHASSIS_CONTROL_H */
