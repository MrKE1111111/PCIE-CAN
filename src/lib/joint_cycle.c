#include "joint_cycle.h"

#include <math.h>

int joint_cycle_init(joint_cycle *cycle, size_t count, size_t member,
                      const double *initial, double first, double second,
                      double leg_s, const joint_motion_limit *limits, size_t *bad_joint)
{
    joint_trajectory check;

    if (bad_joint != NULL) {
        *bad_joint = count;
    }
    if (cycle == NULL || count == 0u || member >= count || initial == NULL || limits == NULL ||
        !isfinite(first) || !isfinite(second) || first == second ||
        !isfinite(leg_s) || leg_s <= 0.0 || !isfinite(2.0 * leg_s)) {
        return -1;
    }
    for (size_t i = 0u; i < count; i++) {
        double target = i == member ? first : initial[i];

        if (joint_trajectory_init(&check, 1u, &initial[i], &target, leg_s, &limits[i], NULL) != 0) {
            if (bad_joint != NULL) {
                *bad_joint = i;
            }
            return -1;
        }
    }
    /* Checking first -> second also bounds the reverse leg: quintic peak
     * velocity and acceleration depend on the absolute displacement. */
    if (joint_trajectory_init(&check, 1u, &first, &second, leg_s, &limits[member], NULL) != 0) {
        if (bad_joint != NULL) {
            *bad_joint = member;
        }
        return -1;
    }
    *cycle = (joint_cycle){count, member, initial, first, second, leg_s};
    return 0;
}

int joint_cycle_sample(const joint_cycle *cycle, double elapsed_s,
                        double *position, double *velocity, double *acceleration,
                        joint_cycle_sample_info *info)
{
    joint_cycle_sample_info sample = {0};
    joint_trajectory segment;
    double leg_elapsed;
    double selected_position, selected_velocity, selected_acceleration;

    if (cycle == NULL || cycle->count == 0u || cycle->member >= cycle->count ||
        cycle->initial == NULL || position == NULL || velocity == NULL || acceleration == NULL ||
        !isfinite(elapsed_s) || !isfinite(cycle->first) || !isfinite(cycle->second) ||
        !isfinite(cycle->leg_s) || cycle->leg_s <= 0.0 || !isfinite(2.0 * cycle->leg_s)) {
        return -1;
    }
    for (size_t i = 0u; i < cycle->count; i++) {
        if (!isfinite(cycle->initial[i])) {
            return -1;
        }
    }
    elapsed_s = fmax(0.0, elapsed_s);
    if (elapsed_s < cycle->leg_s) {
        sample.stage = JOINT_CYCLE_APPROACH;
        sample.segment_start = cycle->initial[cycle->member];
        sample.segment_target = cycle->first;
        leg_elapsed = elapsed_s;
    } else {
        double repeating_time = elapsed_s - cycle->leg_s;
        double period = 2.0 * cycle->leg_s;
        double phase = fmod(repeating_time, period);
        double completed = floor(repeating_time / period);

        sample.completed_cycles = completed >= (double)UINT64_MAX ? UINT64_MAX : (uint64_t)completed;
        if (phase < cycle->leg_s) {
            sample.stage = JOINT_CYCLE_TO_SECOND;
            sample.segment_start = cycle->first;
            sample.segment_target = cycle->second;
            leg_elapsed = phase;
        } else {
            sample.stage = JOINT_CYCLE_TO_FIRST;
            sample.segment_start = cycle->second;
            sample.segment_target = cycle->first;
            leg_elapsed = phase - cycle->leg_s;
        }
    }
    segment = (joint_trajectory){1u, &sample.segment_start, &sample.segment_target, cycle->leg_s};
    if (joint_trajectory_sample(&segment, leg_elapsed, &selected_position,
                                &selected_velocity, &selected_acceleration) != 0) {
        return -1;
    }
    for (size_t i = 0u; i < cycle->count; i++) {
        position[i] = i == cycle->member ? selected_position : cycle->initial[i];
        velocity[i] = i == cycle->member ? selected_velocity : 0.0;
        acceleration[i] = i == cycle->member ? selected_acceleration : 0.0;
    }
    if (info != NULL) {
        *info = sample;
    }
    return 0;
}
