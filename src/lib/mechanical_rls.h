#ifndef MECHANICAL_RLS_H
#define MECHANICAL_RLS_H

#include <stdbool.h>
#include <stdint.h>

enum {
    MECHANICAL_RLS_PARAMETER_COUNT = 4,
};

typedef struct
{
    double upper[MECHANICAL_RLS_PARAMETER_COUNT][MECHANICAL_RLS_PARAMETER_COUNT];
    double rhs[MECHANICAL_RLS_PARAMETER_COUNT];
    double forgetting_factor;
    double forgetting_scale;
    double weighted_residual_sum;
    double total_weight;
    uint64_t window_duration_us;
    uint64_t window_start_us;
    double window_start_velocity_rad_s;
    double window_start_position_rad;
    double velocity_integral_rad;
    double torque_integral_nm_s;
    uint64_t last_time_us;
    double last_velocity_rad_s;
    double last_torque_nm;
    unsigned int forward_windows;
    unsigned int reverse_windows;
    unsigned int skipped_intervals;
    bool have_sample;
    bool use_position;
} mechanical_rls;

typedef struct
{
    double inertia_kg_m2;
    double viscous_friction_nm_per_rad_s;
    double coulomb_friction_nm;
    double load_offset_nm;
    double torque_residual_rms_nm;
} mechanical_rls_result;

void mechanical_rls_init(mechanical_rls *fit, uint64_t window_duration_us, double forgetting_factor);
bool mechanical_rls_update(mechanical_rls *fit, uint64_t time_us, double velocity_rad_s, double torque_nm);
/* Position must be continuous in output-shaft radians. */
bool mechanical_rls_update_position(mechanical_rls *fit, uint64_t time_us, double position_rad,
                                    double velocity_rad_s, double torque_nm);
bool mechanical_rls_get_result(const mechanical_rls *fit, mechanical_rls_result *result);

#endif
