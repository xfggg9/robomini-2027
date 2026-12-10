#include "odometry.h"
#include <math.h>
#include <string.h>

static float wrap_pi(float a)
{
    while (a > 3.14159265358979323846f) a -= 6.28318530717958647692f;
    while (a < -3.14159265358979323846f) a += 6.28318530717958647692f;
    return a;
}

void odometry_reset(Odometry *od, float x, float y, float yaw)
{
    od->pose.x = x;
    od->pose.y = y;
    od->pose.yaw = yaw;
}

void odometry_update_travel(Odometry *od, const float travel_m[4], float dt,
                            float yaw_measured, uint8_t has_yaw)
{
    WheelSpeed wheel;
    BodySpeed body;
    float dtheta, mid_yaw, c, s, dx, dy;

    if (dt <= 0.0f) return;
    wheel.lf = travel_m[0] / dt;
    wheel.rf = travel_m[1] / dt;
    wheel.lr = travel_m[2] / dt;
    wheel.rr = travel_m[3] / dt;
    mecanum_forward(&wheel, &body);

    dtheta = has_yaw ? wrap_pi(yaw_measured - od->pose.yaw) : body.wz * dt;
    mid_yaw = od->pose.yaw + 0.5f * dtheta;
    c = cosf(mid_yaw);
    s = sinf(mid_yaw);
    dx = (body.vx * c - body.vy * s) * dt;
    dy = (body.vx * s + body.vy * c) * dt;

    od->pose.x += dx;
    od->pose.y += dy;
    od->pose.yaw = wrap_pi(od->pose.yaw + dtheta);
}

void odometry_update_counts(Odometry *od, const int32_t delta_counts[4], float dt,
                            float yaw_measured, uint8_t has_yaw)
{
    float travel[4];
    const float counts_to_m = CHASSIS_WHEEL_CIRCUMFERENCE_M /
                              CHASSIS_ENCODER_COUNTS_PER_WHEEL_REV;
    for (int i = 0; i < 4; ++i) {
        travel[i] = (float)delta_counts[i] * counts_to_m;
    }
    odometry_update_travel(od, travel, dt, yaw_measured, has_yaw);
}
