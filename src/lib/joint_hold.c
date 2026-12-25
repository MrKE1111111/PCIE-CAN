#include "joint_hold.h"

#include <math.h>
#include <string.h>

void joint_hold_reset(joint_hold_filter *filter)
{
    memset(filter, 0, sizeof(*filter));
}

static void begin_observation(joint_hold_filter *filter, double target,
                               double position, uint64_t feedback_us)
{
    joint_hold_reset(filter);
    filter->observing = true;
    filter->target = target;
    filter->position_min = filter->position_max = position;
    filter->window_start_us = filter->last_feedback_us = feedback_us;
}

double joint_hold_velocity(joint_hold_filter *filter, bool holding,
                           double target, double reference_velocity,
                           double position, double raw_velocity,
                           double position_step, double velocity_step,
                           uint64_t feedback_us)
{
    /* The small allowance covers float cancellation in MIT decoding. Only the
     * two central speed codes qualify; the next noncentral code releases it. */
    const double speed_band = 0.5001 * velocity_step + 1e-9;
    if (!holding || !isfinite(target) || !isfinite(reference_velocity) ||
        !isfinite(position) || !isfinite(raw_velocity) ||
        !isfinite(position_step) || position_step <= 0.0 ||
        !isfinite(velocity_step) || velocity_step <= 0.0 ||
        fabs(reference_velocity) > 1e-12 || feedback_us == 0u ||
        fabs(raw_velocity) > speed_band) {
        joint_hold_reset(filter);
        return raw_velocity;
    }
    if (!filter->observing || fabs(target - filter->target) > 1e-12 ||
        feedback_us <= filter->last_feedback_us ||
        feedback_us - filter->last_feedback_us > JOINT_HOLD_MAX_SAMPLE_GAP_US) {
        /* Reused/backwards timestamps must never count as stationary history. */
        begin_observation(filter, target, position, feedback_us);
        return raw_velocity;
    }
    filter->last_feedback_us = feedback_us;
    if (filter->zero_velocity) {
        if (fabs(position - filter->zero_anchor) > 3.05 * position_step) {
            begin_observation(filter, target, position, feedback_us);
            return raw_velocity;
        }
    } else {
        filter->position_min = fmin(filter->position_min, position);
        filter->position_max = fmax(filter->position_max, position);
        if (filter->position_max - filter->position_min > 2.05 * position_step) {
            begin_observation(filter, target, position, feedback_us);
            return raw_velocity;
        }
        if (feedback_us - filter->window_start_us < JOINT_HOLD_SETTLE_US)
            return raw_velocity;
        filter->zero_velocity = true;
        filter->zero_anchor = 0.5 * (filter->position_min + filter->position_max);
    }
    const double error = fabs(target - position);
    if (filter->integral_frozen) {
        if (error > JOINT_HOLD_INTEGRAL_EXIT_RAD) filter->integral_frozen = false;
    } else if (error < JOINT_HOLD_INTEGRAL_ENTER_RAD) {
        filter->integral_frozen = true;
    }
    return 0.0;
}
