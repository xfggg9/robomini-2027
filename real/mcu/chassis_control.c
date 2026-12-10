#include "chassis_control.h"
#include "chassis_config.h"
#include "encoder.h"
#include "l298n.h"
#include "mecanum.h"
#include <math.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float slew(float current, float target, float accel, float dt)
{
    float step = accel * dt;
    if (target > current) return fminf(target, current + step);
    return fmaxf(target, current - step);
}

void chassis_init(Chassis *c)
{
    c->last_vx = 0.0f;
    c->last_vy = 0.0f;
    c->last_wz = 0.0f;
    for (int i = 0; i < 4; ++i) {
        c->last_duty[i] = 0.0f;
        c->last_counts[i] = 0;
    }
    odometry_reset(&c->odom, 0.0f, 0.0f, 0.0f);
    encoder_init_all();
    l298n_init();
}

void chassis_emergency_stop(Chassis *c)
{
    c->last_vx = 0.0f;
    c->last_vy = 0.0f;
    c->last_wz = 0.0f;
    for (int i = 0; i < 4; ++i) c->last_duty[i] = 0.0f;
    l298n_estop();
}

void chassis_brake(Chassis *c)
{
    c->last_vx = 0.0f;
    c->last_vy = 0.0f;
    c->last_wz = 0.0f;
    for (int i = 0; i < 4; ++i) c->last_duty[i] = 0.0f;
    l298n_brake();
}

void chassis_disable(Chassis *c)
{
    c->last_vx = 0.0f;
    c->last_vy = 0.0f;
    c->last_wz = 0.0f;
    for (int i = 0; i < 4; ++i) c->last_duty[i] = 0.0f;
    l298n_disable();
}

void chassis_set_body_velocity(Chassis *c, float vx, float vy, float wz, float dt)
{
    MecanumCommand cmd;
    float tx, ty, tw, ax, ay;
    if (dt <= 0.0f) return;

    tx = clampf(vx, -CHASSIS_MAX_VX_MPS, CHASSIS_MAX_VX_MPS);
    ty = clampf(vy, -CHASSIS_MAX_VY_MPS, CHASSIS_MAX_VY_MPS);
    tw = clampf(wz, -CHASSIS_MAX_WZ_RADPS, CHASSIS_MAX_WZ_RADPS);

    ax = (fabsf(tx) < fabsf(c->last_vx)) ? CHASSIS_MAX_DECEL_MPS2 : CHASSIS_MAX_ACCEL_MPS2;
    ay = (fabsf(ty) < fabsf(c->last_vy)) ? CHASSIS_MAX_DECEL_MPS2 : CHASSIS_MAX_ACCEL_MPS2;
    c->last_vx = slew(c->last_vx, tx, ax, dt);
    c->last_vy = slew(c->last_vy, ty, ay, dt);
    c->last_wz = slew(c->last_wz, tw, CHASSIS_MAX_ALPHA_RADPS2, dt);

    mecanum_solve(c->last_vx, c->last_vy, c->last_wz, &cmd);
    c->last_duty[0] = cmd.duty.lf;
    c->last_duty[1] = cmd.duty.rf;
    c->last_duty[2] = cmd.duty.lr;
    c->last_duty[3] = cmd.duty.rr;
    l298n_set_wheel_duties(c->last_duty);
}

void chassis_update_odometry(Chassis *c, float dt, float yaw_measured, uint8_t has_yaw)
{
    int32_t counts[4];
    encoder_read_all(counts);
    odometry_update_counts(&c->odom, counts, dt, yaw_measured, has_yaw);
}

void chassis_step(Chassis *c, float vx, float vy, float wz, float dt,
                  float yaw_measured, uint8_t has_yaw)
{
    chassis_set_body_velocity(c, vx, vy, wz, dt);
    chassis_update_odometry(c, dt, yaw_measured, has_yaw);
}
