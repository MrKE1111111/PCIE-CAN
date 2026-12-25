#ifndef JOINT_HOLD_H
#define JOINT_HOLD_H

#include <stdbool.h>
#include <stdint.h>

/* Initial holding thresholds, not accuracy guarantees. */
#define JOINT_HOLD_SETTLE_US 200000u
#define JOINT_HOLD_MAX_SAMPLE_GAP_US 10000u
#define JOINT_HOLD_INTEGRAL_ENTER_RAD 0.0017453292519943296 /* 0.1 degree */
#define JOINT_HOLD_INTEGRAL_EXIT_RAD 0.0034906585039886592  /* 0.2 degree */

typedef struct {
    bool observing;
    bool zero_velocity;
    bool integral_frozen;
    uint64_t window_start_us;
    uint64_t last_feedback_us;
    double target;
    double position_min;
    double position_max;
    double zero_anchor;
} joint_hold_filter;

void joint_hold_reset(joint_hold_filter *filter);

/* Use receive timestamps and NEW feedback only. No allocation or hardware IO.
 * Raw reply fields are never changed. Actual motion below encoder resolution
 * cannot be distinguished from rest; anchor displacement releases the filter. */
double joint_hold_velocity(joint_hold_filter *filter, bool holding,
                           double target, double reference_velocity,
                           double position, double raw_velocity,
                           double position_step, double velocity_step,
                           uint64_t feedback_us);

#endif
