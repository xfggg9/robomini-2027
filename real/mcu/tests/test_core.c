/* host 侧纯算法测试：gcc -I real/mcu test_core.c ../mecanum.c ../odometry.c -lm */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "mecanum.h"
#include "odometry.h"

static int near(float a, float b) { return fabsf(a - b) < 1e-5f; }

int main(void)
{
    MecanumCommand c;
    BodySpeed b;
    Odometry od;
    int32_t counts[4] = {0, 0, 0, 0};

    /* 绝对尺度：纯前进时四轮 = vx，不能是 0.707*vx */
    mecanum_solve(0.10f, 0.0f, 0.0f, &c);
    assert(near(c.wheel.lf, 0.10f));
    assert(near(c.wheel.rf, 0.10f));
    assert(near(c.wheel.lr, 0.10f));
    assert(near(c.wheel.rr, 0.10f));

    /* 纯左移 */
    mecanum_solve(0.0f, 0.10f, 0.0f, &c);
    assert(near(c.wheel.lf, -0.10f));
    assert(near(c.wheel.rf, +0.10f));
    assert(near(c.wheel.lr, +0.10f));
    assert(near(c.wheel.rr, -0.10f));

    /* 逆解→正解 */
    mecanum_solve(0.05f, 0.02f, 0.10f, &c);
    mecanum_forward(&c.wheel, &b);
    assert(near(b.vx, 0.05f) && near(b.vy, 0.02f) && near(b.wz, 0.10f));

    /* 饱和 */
    mecanum_solve(10.0f, 0.0f, 0.0f, &c);
    assert(c.saturated == 1u);
    assert(near(c.wheel.lf, CHASSIS_MAX_WHEEL_MPS));

    /* 编码器：11880 counts/轮转、周长 pi*0.1 */
    odometry_reset(&od, 0.0f, 0.0f, 0.0f);
    int32_t nav[4] = {
        (int32_t)(CHASSIS_ENCODER_COUNTS_PER_WHEEL_REV / 10.0f),
        (int32_t)(CHASSIS_ENCODER_COUNTS_PER_WHEEL_REV / 10.0f),
        (int32_t)(CHASSIS_ENCODER_COUNTS_PER_WHEEL_REV / 10.0f),
        (int32_t)(CHASSIS_ENCODER_COUNTS_PER_WHEEL_REV / 10.0f)
    };
    (void)counts;
    odometry_update_counts(&od, nav, 1.0f, 0.0f, 0u);
    /* 每轮 1/10 周长 = pi*0.01 m，四轮同向前进 */
    assert(near(od.pose.x, CHASSIS_WHEEL_CIRCUMFERENCE_M / 10.0f));

    puts("C core tests passed");
    return 0;
}
