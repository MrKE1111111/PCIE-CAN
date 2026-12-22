#ifndef JOINT_TRAJECTORY_H
#define JOINT_TRAJECTORY_H

#include <stddef.h>

/* All positions refer to joint output-shaft angles, in radians. */
typedef struct
{
    double position_min;
    double position_max;
    double velocity_max;
    double acceleration_max;
} joint_motion_limit;

typedef struct
{
    size_t count;
    const double *start;
    const double *target;
    double duration_s;
} joint_trajectory;

/* Build an absolute target without any hardware or arm-specific assumptions.
 * Arrays contain count elements; target may alias start or delta. */
int joint_target_from_delta(size_t count, const double *start,
                            const double *delta, double *target);

/* Validate endpoints and analytic peak velocity/acceleration. Arrays are
 * borrowed: start and target must remain unchanged for the plan lifetime.
 * IK callers can pass their absolute target directly to this function.
 * bad_joint is count for an argument error, otherwise the failing index.
 * A failed initialization leaves trajectory unchanged. */
int joint_trajectory_init(joint_trajectory *trajectory, size_t count,
                           const double *start, const double *target,
                           double duration_s, const joint_motion_limit *limits,
                           size_t *bad_joint);

/* Output arrays must have trajectory->count elements. Times outside [0,T]
 * hold the corresponding endpoint with zero velocity and acceleration. */
int joint_trajectory_sample(const joint_trajectory *trajectory, double elapsed_s,
                             double *position, double *velocity, double *acceleration);

#endif
