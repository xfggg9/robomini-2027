/** @file chassis_control.h  周期控制 + 里程计入口。 */
#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include <stdint.h>
#include "odometry.h"

typedef struct {
    float last_vx;
    float last_vy;
    float last_wz;
    float last_duty[4];
    Odometry odom;
    int32_t last_counts[4];
} Chassis;

void chassis_init(Chassis *c);
void chassis_emergency_stop(Chassis *c); /* 短路制动，失联保护调用 */
void chassis_brake(Chassis *c);
void chassis_disable(Chassis *c); /* 滑行/维护 */
/** 输入车体速度；内部限幅/加速度限制/轮级饱和后写 L298N。 */
void chassis_set_body_velocity(Chassis *c, float vx, float vy, float wz, float dt);
/** 读编码器并更新里程计；yaw 无陀螺时传 has_yaw=0。 */
void chassis_update_odometry(Chassis *c, float dt, float yaw_measured, uint8_t has_yaw);
/** 控制周期调用：速度下发 + 编码器里程计。 */
void chassis_step(Chassis *c, float vx, float vy, float wz, float dt,
                  float yaw_measured, uint8_t has_yaw);

#endif /* CHASSIS_CONTROL_H */
