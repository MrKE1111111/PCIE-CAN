#ifndef MECHANICAL_EKF_H
#define MECHANICAL_EKF_H

#include <stdbool.h>
#include <stdint.h>

enum {
    MECHANICAL_EKF_STATE_SIZE = 6,
};

typedef enum
{
    MECHANICAL_EKF_EULER,
    MECHANICAL_EKF_EXPONENTIAL,
} mechanical_ekf_discretization;

typedef struct
{
    double velocity_mean;
    double torque_mean;
    double velocity_m2;
    double torque_m2;
    double velocity_torque_sum;
    unsigned int count;
} mechanical_ekf_excitation;

typedef struct
{
    double state[MECHANICAL_EKF_STATE_SIZE];
    double covariance[MECHANICAL_EKF_STATE_SIZE][MECHANICAL_EKF_STATE_SIZE];
    double velocity_variance;
    double position_variance;
    double min_velocity;
    double min_torque_std;
    bool estimate_load_offset;
    bool use_position;
    mechanical_ekf_discretization discretization;
    uint64_t last_time_us;
    double last_velocity;
    double last_torque;
    mechanical_ekf_excitation forward;
    mechanical_ekf_excitation reverse;
    double innovation_squared_sum;
    double position_innovation_squared_sum;
    unsigned int updates;
    unsigned int skipped_intervals;
    bool have_sample;
    bool failed;
} mechanical_ekf;

typedef struct
{
    double inertia_kg_m2;
    double viscous_friction_nm_per_rad_s;
    double coulomb_friction_nm;
    double load_offset_nm;
    double inertia_std_kg_m2;
    double speed_innovation_rms_rad_s;
    double position_innovation_rms_rad;
} mechanical_ekf_result;

bool mechanical_ekf_init(mechanical_ekf *filter, double velocity_resolution_rad_s,
                         double torque_resolution_nm, bool estimate_load_offset,
                         mechanical_ekf_discretization discretization, double initial_inertia_kg_m2);
void mechanical_ekf_update(mechanical_ekf *filter, uint64_t time_us,
                           double velocity_rad_s, double torque_nm);
/* Position must be continuous in output-shaft radians. */
void mechanical_ekf_update_position(mechanical_ekf *filter, uint64_t time_us, double position_rad,
                                    double velocity_rad_s, double torque_nm);
bool mechanical_ekf_get_result(const mechanical_ekf *filter, mechanical_ekf_result *result);

#endif
