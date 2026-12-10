/** @file odometry.h  轮速/编码器里程计（无 HAL 依赖）。 */
#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <stdint.h>
#include "chassis_math.h"
#include "mecanum.h"

typedef struct {
    float x;
    float y;
    float yaw;
} Pose2D;

typedef struct {
    Pose2D pose;
} Odometry;

void odometry_reset(Odometry *od, float x, float y, float yaw);
/** 四个轮子的**滚动位移**（m，已按前进方向取正）。 */
void odometry_update_travel(Odometry *od, const float travel_m[4], float dt,
                            float yaw_measured, uint8_t has_yaw);
/** 四个轮子的编码器计数差（已按前进方向取正）。 */
void odometry_update_counts(Odometry *od, const int32_t delta_counts[4], float dt,
                            float yaw_measured, uint8_t has_yaw);

#endif /* ODOMETRY_H */
