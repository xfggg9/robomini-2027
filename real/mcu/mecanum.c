#include "mecanum.h"
#include <math.h>

void mecanum_inverse(float vx, float vy, float wz, WheelSpeed *out)
{
    const float k = CHASSIS_K_M;
    /* 官方/生态 ±1 系数；45° 辊子不再乘 cos45 */
    out->lf = vx - vy - k * wz;
    out->rf = vx + vy + k * wz;
    out->lr = vx + vy - k * wz;
    out->rr = vx - vy + k * wz;
}

void mecanum_forward(const WheelSpeed *in, BodySpeed *out)
{
    out->vx = 0.25f * (in->lf + in->rf + in->lr + in->rr);
    out->vy = 0.25f * (-in->lf + in->rf + in->lr - in->rr);
    out->wz = (-in->lf + in->rf - in->lr + in->rr) / (4.0f * CHASSIS_K_M);
}

float mecanum_wheel_to_duty(float wheel_mps)
{
    /* wheel = rpm/60 * circumference * ratio * duty */
    return wheel_mps / (CHASSIS_NOMINAL_RPM / 60.0f *
                         CHASSIS_WHEEL_CIRCUMFERENCE_M *
                         CHASSIS_TRANSMISSION_RATIO);
}

float mecanum_duty_to_wheel(float duty)
{
    return duty * CHASSIS_NOMINAL_RPM / 60.0f *
           CHASSIS_WHEEL_CIRCUMFERENCE_M * CHASSIS_TRANSMISSION_RATIO;
}

void mecanum_solve(float vx, float vy, float wz, MecanumCommand *out)
{
    WheelSpeed raw;
    float peak, scale;
    mecanum_inverse(vx, vy, wz, &raw);
    peak = fmaxf(fmaxf(fabsf(raw.lf), fabsf(raw.rf)),
                 fmaxf(fabsf(raw.lr), fabsf(raw.rr)));
    scale = 1.0f;
    if (peak > CHASSIS_MAX_WHEEL_MPS) {
        scale = CHASSIS_MAX_WHEEL_MPS / peak;
    }
    out->wheel.lf = raw.lf * scale;
    out->wheel.rf = raw.rf * scale;
    out->wheel.lr = raw.lr * scale;
    out->wheel.rr = raw.rr * scale;
    out->duty.lf = mecanum_wheel_to_duty(out->wheel.lf);
    out->duty.rf = mecanum_wheel_to_duty(out->wheel.rf);
    out->duty.lr = mecanum_wheel_to_duty(out->wheel.lr);
    out->duty.rr = mecanum_wheel_to_duty(out->wheel.rr);
    out->saturation_scale = scale;
    out->saturated = (scale < 0.999999f) ? 1u : 0u;
}
