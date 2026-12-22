#include "joint_trajectory.h"

#include <math.h>

int joint_target_from_delta(size_t count, const double *start,
                            const double *delta, double *target)
{
    if (count == 0u || start == NULL || delta == NULL || target == NULL) {
        return -1;
    }
    /* Validate first so a rejected command cannot partially change a target. */
    for (size_t i = 0u; i < count; i++) {
        if (!isfinite(start[i]) || !isfinite(delta[i]) || !isfinite(start[i] + delta[i])) {
            return -1;
        }
    }
    for (size_t i = 0u; i < count; i++) {
        target[i] = start[i] + delta[i];
    }
    return 0;
}

int joint_trajectory_init(joint_trajectory *trajectory, size_t count,
                           const double *start, const double *target,
                           double duration_s, const joint_motion_limit *limits,
                           size_t *bad_joint)
{
    if (bad_joint != NULL) {
        *bad_joint = count;
    }
    if (trajectory == NULL || count == 0u || start == NULL || target == NULL ||
        limits == NULL || !isfinite(duration_s) || duration_s <= 0.0) {
        return -1;
    }
    for (size_t i = 0u; i < count; i++) {
        const joint_motion_limit *limit = &limits[i];
        double distance = fabs(target[i] - start[i]);
        double peak_velocity = (15.0 / 8.0) * distance / duration_s;
        double peak_acceleration = (10.0 / sqrt(3.0)) * (distance / duration_s) / duration_s;

        if (!isfinite(start[i]) || !isfinite(target[i]) || !isfinite(distance) ||
            !isfinite(limit->position_min) || !isfinite(limit->position_max) ||
            !isfinite(limit->velocity_max) || !isfinite(limit->acceleration_max) ||
            limit->position_min >= limit->position_max || limit->velocity_max <= 0.0 ||
            limit->acceleration_max <= 0.0 || start[i] < limit->position_min ||
            start[i] > limit->position_max || target[i] < limit->position_min ||
            target[i] > limit->position_max || !isfinite(peak_velocity) ||
            !isfinite(peak_acceleration) || peak_velocity > limit->velocity_max ||
            peak_acceleration > limit->acceleration_max) {
            if (bad_joint != NULL) {
                *bad_joint = i;
            }
            return -1;
        }
    }
    *trajectory = (joint_trajectory){count, start, target, duration_s};
    return 0;
}

int joint_trajectory_sample(const joint_trajectory *trajectory, double elapsed_s,
                             double *position, double *velocity, double *acceleration)
{
    double s;
    double progress;
    double rate;
    double curvature;

    if (trajectory == NULL || trajectory->count == 0u || trajectory->start == NULL ||
        trajectory->target == NULL || position == NULL || velocity == NULL ||
        acceleration == NULL || !isfinite(elapsed_s) ||
        !isfinite(trajectory->duration_s) || trajectory->duration_s <= 0.0) {
        return -1;
    }
    s = fmin(1.0, fmax(0.0, elapsed_s / trajectory->duration_s));
    progress = s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
    rate = 30.0 * s * s * (1.0 - s) * (1.0 - s) / trajectory->duration_s;
    curvature = (60.0 * s * (1.0 - s) * (1.0 - 2.0 * s) /
                 trajectory->duration_s) / trajectory->duration_s;
    for (size_t i = 0u; i < trajectory->count; i++) {
        double distance = trajectory->target[i] - trajectory->start[i];

        if (!isfinite(trajectory->start[i]) || !isfinite(trajectory->target[i]) ||
            !isfinite(distance) || !isfinite(trajectory->start[i] + distance * progress) ||
            !isfinite(distance * rate) || !isfinite(distance * curvature)) {
            return -1;
        }
    }
    for (size_t i = 0u; i < trajectory->count; i++) {
        double distance = trajectory->target[i] - trajectory->start[i];

        position[i] = trajectory->start[i] + distance * progress;
        velocity[i] = distance * rate;
        acceleration[i] = distance * curvature;
    }
    return 0;
}
