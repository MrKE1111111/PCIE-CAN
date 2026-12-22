#include "joint_cycle.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(test) do { if (!(test)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #test); exit(1); \
} } while (0)

static void test_count(size_t count)
{
    double *memory = calloc(count * 7u, sizeof(*memory));
    joint_motion_limit *limits = calloc(count, sizeof(*limits));
    double *initial = memory;
    double *q = initial + count;
    double *v = q + count;
    double *a = v + count;
    double *q_after = a + count;
    double *v_after = q_after + count;
    double *a_after = v_after + count;
    size_t member = count - 1u;
    size_t bad;
    joint_cycle cycle;
    joint_cycle_sample_info info;
    const double times[] = {-1, 0, 10, 15, 20, 25, 30, 40, 50, 1000030};
    const double positions[] = {1.2, 1.2, -0.5, 0.5, 1.5, 0.5, -0.5, 1.5, -0.5, -0.5};

    CHECK(memory != NULL && limits != NULL);
    for (size_t i = 0u; i < count; i++) {
        initial[i] = 0.01 * i;
        limits[i] = (joint_motion_limit){-3, 3, 0.5, 1};
    }
    initial[member] = 1.2;
    CHECK(joint_cycle_init(&cycle, count, member, initial, -0.5, 1.5, 10.0, limits, &bad) == 0);
    for (size_t n = 0u; n < sizeof(times) / sizeof(times[0]); n++) {
        CHECK(joint_cycle_sample(&cycle, times[n], q, v, a, &info) == 0);
        CHECK(fabs(q[member] - positions[n]) < 1e-10);
        for (size_t i = 0u; i < count; i++) {
            if (i != member) {
                CHECK(q[i] == initial[i] && v[i] == 0.0 && a[i] == 0.0);
            }
        }
        if (times[n] == 10.0) {
            CHECK(info.stage == JOINT_CYCLE_TO_SECOND && info.completed_cycles == 0u);
            CHECK(info.segment_start == -0.5 && info.segment_target == 1.5);
        }
        if (times[n] == 20.0) {
            CHECK(info.stage == JOINT_CYCLE_TO_FIRST);
            CHECK(info.segment_start == 1.5 && info.segment_target == -0.5);
        }
        if (times[n] == 30.0) {
            CHECK(info.completed_cycles == 1u);
        }
        if (times[n] == 50.0) {
            CHECK(info.completed_cycles == 2u);
        }
    }
    /* Positions and the first two derivatives remain continuous at each
     * turnaround, including the transition from approach to cycling. */
    for (unsigned int n = 1u; n <= 8u; n++) {
        double t = n * 10.0;
        CHECK(joint_cycle_sample(&cycle, t - 1e-5, q, v, a, NULL) == 0);
        CHECK(joint_cycle_sample(&cycle, t + 1e-5, q_after, v_after, a_after, NULL) == 0);
        CHECK(fabs(q[member] - q_after[member]) < 1e-8);
        CHECK(fabs(v[member] - v_after[member]) < 1e-8);
        CHECK(fabs(a[member] - a_after[member]) < 1e-4);
    }
    for (unsigned int n = 0u; n < 5000u; n++) {
        double t = n * 0.01;
        CHECK(joint_cycle_sample(&cycle, t, q, v, a, NULL) == 0);
        CHECK(q[member] >= -0.5 - 1e-12 && q[member] <= 1.5 + 1e-12);
        CHECK(fabs(v[member]) <= 0.5 && fabs(a[member]) <= 1.0);
        CHECK(joint_cycle_sample(&cycle, t + 1e-6, q_after, v_after, a_after, NULL) == 0);
        CHECK(fabs((q_after[member] - q[member]) / 1e-6 - v[member]) < 1e-6);
        CHECK(fabs((v_after[member] - v[member]) / 1e-6 - a[member]) < 1e-6);
    }
    free(limits);
    free(memory);
}

static void test_rejections(void)
{
    const double initial[] = {0.0, 1.5};
    joint_motion_limit limits[] = {{-3, 3, 0.5, 1}, {-0.95993, 1.6581, 0.5, 1}};
    joint_cycle cycle = {99u, 0u, NULL, 0.0, 0.0, 0.0};
    size_t bad;

    CHECK(joint_cycle_init(&cycle, 2u, 1u, initial, -2.0, 0.0, 10, limits, &bad) != 0 && bad == 1u);
    CHECK(joint_cycle_init(&cycle, 2u, 1u, initial, -0.5, 1.7, 10, limits, &bad) != 0 && bad == 1u);
    CHECK(joint_cycle_init(&cycle, 2u, 1u, initial, -0.5, 1.5, 4, limits, &bad) != 0);
    limits[1].acceleration_max = 0.01;
    CHECK(joint_cycle_init(&cycle, 2u, 1u, initial, -0.5, 1.5, 10, limits, &bad) != 0);
    limits[1].acceleration_max = 1.0;
    CHECK(joint_cycle_init(&cycle, 2u, 2u, initial, -0.5, 1.5, 10, limits, &bad) != 0);
    CHECK(joint_cycle_init(&cycle, 0u, 0u, initial, -0.5, 1.5, 10, limits, &bad) != 0);
    CHECK(joint_cycle_init(&cycle, 2u, 1u, initial, -0.5, -0.5, 10, limits, &bad) != 0);
    CHECK(joint_cycle_init(&cycle, 2u, 1u, initial, NAN, 1.5, 10, limits, &bad) != 0);
    CHECK(joint_cycle_init(&cycle, 2u, 1u, initial, -0.5, 1.5, 0, limits, &bad) != 0);
    CHECK(cycle.count == 99u);
    CHECK(joint_cycle_init(&cycle, 2u, 1u, initial, -0.5, 1.5, 10, limits, &bad) == 0);
    {
        double q[2], v[2], a[2];
        CHECK(joint_cycle_sample(&cycle, NAN, q, v, a, NULL) != 0);
    }
}

int main(void)
{
    const size_t counts[] = {1u, 3u, 7u, 11u};
    for (size_t i = 0u; i < sizeof(counts) / sizeof(counts[0]); i++) {
        test_count(counts[i]);
    }
    test_rejections();
    puts("joint_cycle: approach, fixed absolute endpoints, smooth turnarounds, arbitrary counts and limits passed");
    return 0;
}
