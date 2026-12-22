#include "joint_trajectory.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(test) do { if (!(test)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #test); exit(1); \
} } while (0)

static void test_count(size_t count)
{
    double *memory = calloc(count * 9u, sizeof(double));
    joint_motion_limit *limits = calloc(count, sizeof(*limits));
    double *start = memory;
    double *delta = start + count;
    double *target = delta + count;
    double *q = target + count;
    double *v = q + count;
    double *a = v + count;
    double *q_after = a + count;
    double *v_after = q_after + count;
    double *a_after = v_after + count;
    joint_trajectory plan;
    size_t bad;

    CHECK(memory != NULL && limits != NULL);
    for (size_t i = 0u; i < count; i++) {
        start[i] = 0.2 + i * 0.01;
        delta[i] = i % 3u == 0u ? 0.2 : (i % 3u == 1u ? -0.1 : 0.0);
        limits[i] = (joint_motion_limit){-2.0, 2.0, 1.0, 1.0};
    }
    CHECK(joint_target_from_delta(count, start, delta, target) == 0);
    CHECK(joint_trajectory_init(&plan, count, start, target, 2.0, limits, &bad) == 0);
    CHECK(plan.count == count);
    CHECK(joint_trajectory_sample(&plan, -1.0, q, v, a) == 0);
    for (size_t i = 0u; i < count; i++) {
        CHECK(q[i] == start[i] && v[i] == 0.0 && a[i] == 0.0);
    }
    CHECK(joint_trajectory_sample(&plan, 1.0, q, v, a) == 0);
    for (size_t i = 0u; i < count; i++) {
        CHECK(fabs(q[i] - (start[i] + target[i]) / 2.0) < 1e-12);
        CHECK(fabs(v[i] - delta[i] * 1.875 / 2.0) < 1e-12);
        CHECK(a[i] == 0.0);
    }
    for (unsigned int k = 1u; k < 1000u; k++) {
        double t = k * 0.002;
        const double epsilon = 1e-6;

        CHECK(joint_trajectory_sample(&plan, t, q, v, a) == 0);
        CHECK(joint_trajectory_sample(&plan, t + epsilon, q_after, v_after, a_after) == 0);
        for (size_t i = 0u; i < count; i++) {
            CHECK(q[i] >= fmin(start[i], target[i]) - 1e-12);
            CHECK(q[i] <= fmax(start[i], target[i]) + 1e-12);
            CHECK(fabs((q_after[i] - q[i]) / epsilon - v[i]) < 1e-6);
            CHECK(fabs((v_after[i] - v[i]) / epsilon - a[i]) < 1e-6);
            CHECK(fabs(v[i]) <= limits[i].velocity_max);
            CHECK(fabs(a[i]) <= limits[i].acceleration_max);
        }
    }
    CHECK(joint_trajectory_sample(&plan, 3.0, q, v, a) == 0);
    for (size_t i = 0u; i < count; i++) {
        CHECK(q[i] == target[i] && v[i] == 0.0 && a[i] == 0.0);
    }
    /* Absolute targets and alias-safe relative targets use the same planner. */
    CHECK(joint_target_from_delta(count, start, delta, delta) == 0);
    for (size_t i = 0u; i < count; i++) {
        CHECK(delta[i] == target[i]);
    }
    free(limits);
    free(memory);
}

static void test_rejections(void)
{
    double start[] = {0.0, 0.1};
    double target[] = {0.2, 0.1};
    double delta[] = {0.1, NAN};
    double output[] = {123.0, 456.0};
    joint_motion_limit limits[] = {{-1, 1, 1, 1}, {-1, 1, 1, 1}};
    joint_trajectory plan = {99u, NULL, NULL, 123.0};
    size_t bad;

    CHECK(joint_target_from_delta(2u, start, delta, output) != 0);
    CHECK(output[0] == 123.0 && output[1] == 456.0);
    CHECK(joint_target_from_delta(0u, start, target, output) != 0);
    CHECK(joint_trajectory_init(&plan, 0u, start, target, 2.0, limits, &bad) != 0);
    CHECK(joint_trajectory_init(&plan, 2u, start, target, NAN, limits, &bad) != 0);
    CHECK(joint_trajectory_init(&plan, 2u, start, target, 0.0, limits, &bad) != 0);
    target[1] = 2.0;
    CHECK(joint_trajectory_init(&plan, 2u, start, target, 2.0, limits, &bad) != 0 && bad == 1u);
    target[1] = 0.1;
    limits[0].velocity_max = 0.1;
    CHECK(joint_trajectory_init(&plan, 2u, start, target, 2.0, limits, &bad) != 0 && bad == 0u);
    limits[0].velocity_max = 1.0;
    limits[0].acceleration_max = 0.1;
    CHECK(joint_trajectory_init(&plan, 2u, start, target, 2.0, limits, &bad) != 0);
    limits[0].acceleration_max = NAN;
    CHECK(joint_trajectory_init(&plan, 2u, start, target, 2.0, limits, &bad) != 0);
    CHECK(plan.count == 99u && plan.duration_s == 123.0);
    limits[0].acceleration_max = 1.0;
    start[0] = -2.0;
    CHECK(joint_trajectory_init(&plan, 2u, start, target, 2.0, limits, &bad) != 0);
    start[0] = DBL_MAX;
    target[0] = -DBL_MAX;
    CHECK(joint_trajectory_init(&plan, 2u, start, target, 2.0, limits, &bad) != 0);
}

int main(void)
{
    const size_t counts[] = {1u, 2u, 3u, 7u, 11u};

    for (size_t i = 0u; i < sizeof(counts) / sizeof(counts[0]); i++) {
        test_count(counts[i]);
    }
    test_rejections();
    puts("joint_trajectory: variable counts, derivatives, endpoints and limits passed");
    return 0;
}
