#ifndef JOINT_CYCLE_H
#define JOINT_CYCLE_H

#include "joint_trajectory.h"
#include <stdint.h>

typedef enum
{
    JOINT_CYCLE_APPROACH,
    JOINT_CYCLE_TO_SECOND,
    JOINT_CYCLE_TO_FIRST,
} joint_cycle_stage;

typedef struct
{
    size_t count;
    size_t member;
    const double *initial;
    double first;
    double second;
    double leg_s;
} joint_cycle;

typedef struct
{
    joint_cycle_stage stage;
    double segment_start;
    double segment_target;
    uint64_t completed_cycles;
} joint_cycle_sample_info;

/* Pure reference generator: move from the measured initial posture to first,
 * then repeat first -> second -> first. Each leg takes leg_s seconds.
 * Other members keep their original reference positions. No hardware access,
 * allocation, controller state or assumptions about group size/body part.
 * initial is borrowed and must remain unchanged throughout execution. */
int joint_cycle_init(joint_cycle *cycle, size_t count, size_t member,
                      const double *initial, double first, double second,
                      double leg_s, const joint_motion_limit *limits, size_t *bad_joint);

int joint_cycle_sample(const joint_cycle *cycle, double elapsed_s,
                        double *position, double *velocity, double *acceleration,
                        joint_cycle_sample_info *info);

#endif
