#include "joint_hold.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); \
} } while (0)

static const double position_step = 25.0 / 65535.0;
static const double velocity_step = 90.0 / 4095.0;
static const double central_velocity = -0.0109901428;

static double sample(joint_hold_filter *f, uint64_t t, double q, double target,
                      double velocity, bool holding)
{
    return joint_hold_velocity(f, holding, target, 0.0, q, velocity,
                                 position_step, velocity_step, t);
}

static void test_stationary_and_release(void)
{
    joint_hold_filter f = {0};
    for (uint64_t ms = 0; ms < 200; ++ms) {
        CHECK(sample(&f, 1000000u + ms * 1000u, 0.0, 0.0,
                      central_velocity, true) == central_velocity);
        CHECK(!f.zero_velocity && !f.integral_frozen);
    }
    CHECK(sample(&f, 1200000u, 0.0, 0.0, central_velocity, true) == 0.0);
    CHECK(f.zero_velocity && f.integral_frozen);
    CHECK(sample(&f, 1201000u, 0.0, 0.0, -central_velocity, true) == 0.0);
    CHECK(sample(&f, 1202000u, 4.0 * position_step, 0.0,
                  central_velocity, true) == central_velocity);
    CHECK(!f.zero_velocity && !f.integral_frozen);
    for (uint64_t ms = 3; ms <= 203; ++ms)
        sample(&f, 1200000u + ms * 1000u, 4.0 * position_step, 0.0,
                 central_velocity, true);
    CHECK(f.zero_velocity);
    CHECK(sample(&f, 1404000u, 4.0 * position_step, 0.0,
                  1.5 * velocity_step, true) != 0.0);
    CHECK(!f.zero_velocity && !f.integral_frozen);
}

static void test_target_motion_and_history(void)
{
    joint_hold_filter f = {0};
    for (uint64_t ms = 0; ms <= 200; ++ms)
        sample(&f, 1000000u + ms*1000u, 0.0, 0.0, central_velocity, true);
    CHECK(f.zero_velocity);
    CHECK(sample(&f, 1201000u, 0.0, 0.01, central_velocity, true) != 0.0);
    CHECK(!f.zero_velocity);
    for (uint64_t ms = 2; ms <= 202; ++ms)
        sample(&f, 1200000u + ms*1000u, 0.0, 0.01, central_velocity, true);
    CHECK(f.zero_velocity && !f.integral_frozen); /* Still correct a large error. */
    CHECK(joint_hold_velocity(&f, true, 0.01, 1e-5, 0, central_velocity,
                              position_step, velocity_step, 1403000u) != 0.0);
    CHECK(!f.observing);
    sample(&f, 1500000u, 0, 0, central_velocity, true);
    /* One sample after a long gap cannot establish stationary history. */
    sample(&f, 1800000u, 0, 0, central_velocity, true);
    CHECK(!f.zero_velocity);
    for (unsigned int k=0; k<300; ++k)
        sample(&f, 1800000u, 0, 0, central_velocity, true);
    CHECK(!f.zero_velocity); /* Reused timestamp does not accumulate time. */
    CHECK(sample(&f, 1801000u, 0, 0, central_velocity, false) != 0.0);
    CHECK(!f.observing);
}

static void test_slow_motion_is_released(void)
{
    joint_hold_filter f = {0};
    for (uint64_t ms=0; ms<=1000; ++ms) {
        /* >2 counts in each 200 ms window: never classify this as rest. */
        sample(&f, 1000000u+ms*1000u, ms * position_step/50.0, 0,
                 central_velocity, true);
        CHECK(!f.zero_velocity);
    }
    joint_hold_reset(&f);
    bool released=false, was_zero=false;
    for (uint64_t ms=0; ms<=1000; ++ms) {
        sample(&f, 1000000u+ms*1000u, ms * position_step/150.0, 0,
                 central_velocity, true);
        if (was_zero && !f.zero_velocity) released=true;
        was_zero |= f.zero_velocity;
    }
    CHECK(was_zero && released); /* Even sub-window drift exceeds fixed anchor. */
}

static void test_integral_hysteresis_and_invalid(void)
{
    joint_hold_filter f = {0};
    /* Coarse synthetic encoder isolates the angle hysteresis from the
     * independent three-count displacement release tested above. */
    for (uint64_t ms=0; ms<=200; ++ms)
        joint_hold_velocity(&f,true,0,0,0,central_velocity,.01,velocity_step,
                              1000000u+ms*1000u);
    CHECK(f.integral_frozen);
    joint_hold_velocity(&f,true,0,0,1.5*JOINT_HOLD_INTEGRAL_ENTER_RAD,
                         central_velocity,.01,velocity_step,1201000u);
    CHECK(f.integral_frozen);
    joint_hold_velocity(&f,true,0,0,1.1*JOINT_HOLD_INTEGRAL_EXIT_RAD,
                         central_velocity,.01,velocity_step,1202000u);
    CHECK(f.zero_velocity && !f.integral_frozen);
    CHECK(isnan(sample(&f,1203000u,0,0,NAN,true)));
    CHECK(!f.observing && !f.integral_frozen);
}

int main(void)
{
    test_stationary_and_release();
    test_target_motion_and_history();
    test_slow_motion_is_released();
    test_integral_hysteresis_and_invalid();
    puts("joint_hold: dwell, central-code correction, motion/stale release and integral hysteresis passed");
    return 0;
}
