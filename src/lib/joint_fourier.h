#ifndef JOINT_FOURIER_H
#define JOINT_FOURIER_H

#include "joint_trajectory.h"
#include <stdint.h>

typedef enum {
    JOINT_FOURIER_RAMP_IN,
    JOINT_FOURIER_PERIODIC,
    JOINT_FOURIER_RAMP_OUT,
    JOINT_FOURIER_HOLD,
} joint_fourier_stage;

typedef struct {
    size_t count;
    size_t harmonics;
    const double *initial;
    const double *offset;
    /* Joint-major arrays: coefficient of harmonic k+1 is [i*harmonics+k]. */
    const double *sine;
    const double *cosine;
    double period_s;
    double ramp_s;
    uint64_t repetitions; /* 0: repeat until externally stopped. */
} joint_fourier;

typedef struct {
    joint_fourier_stage stage;
    double phase_s;
    uint64_t completed_periods; /* Excludes both ramps. */
} joint_fourier_sample_info;

/* qF(tau) = offset + sum(a_k sin(k*w*tau) + b_k cos(k*w*tau)).
 * tau=t-ramp_s, so the unmodified periodic interval starts at phase zero.
 * Quintic weights blend initial -> qF and (for finite repetitions) qF -> qF(0).
 * Position, velocity and acceleration are continuous for arbitrary coefficients.
 * All arrays are borrowed, immutable throughout execution; no allocations or IO.
 * Validation uses conservative analytic envelopes, including ramp derivatives.
 * Failure leaves plan unchanged. bad_joint=count denotes an argument error. */
int joint_fourier_init(joint_fourier *plan, size_t count, size_t harmonics,
                       const double *initial, const double *offset,
                       const double *sine, const double *cosine,
                       double period_s, double ramp_s, uint64_t repetitions,
                       const joint_motion_limit *limits, size_t *bad_joint);

int joint_fourier_sample(const joint_fourier *plan, double elapsed_s,
                         double *position, double *velocity, double *acceleration,
                         joint_fourier_sample_info *info);

#endif
