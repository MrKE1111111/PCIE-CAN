#include "mechanical_ekf.h"

#include <math.h>
#include <string.h>

enum {
    POSITION, OMEGA, D, E, C, F,
    MIN_UPDATES = 30,
    MAX_GAP_US = 50000,
};

typedef double covariance_matrix[MECHANICAL_EKF_STATE_SIZE][MECHANICAL_EKF_STATE_SIZE];

bool mechanical_ekf_init(mechanical_ekf *filter, double velocity_resolution_rad_s,
                         double torque_resolution_nm, bool estimate_load_offset,
                         mechanical_ekf_discretization discretization, double initial_inertia_kg_m2)
{
    const double initial_viscous_friction_nm_per_rad_s = 0.001;
    const double velocity_std = fmax(0.05, velocity_resolution_rad_s);
    double inverse_inertia;
    double inverse_inertia_variance;

    if (!isfinite(initial_inertia_kg_m2) || initial_inertia_kg_m2 <= 0.0) {
        return false;
    }
    inverse_inertia = 1.0 / initial_inertia_kg_m2;
    inverse_inertia_variance = inverse_inertia * inverse_inertia;
    if (!isfinite(inverse_inertia_variance) || inverse_inertia_variance <= 0.0) {
        return false;
    }

    memset(filter, 0, sizeof(*filter));
    filter->state[D] = inverse_inertia;
    filter->state[E] = initial_viscous_friction_nm_per_rad_s * inverse_inertia;
    filter->estimate_load_offset = estimate_load_offset;
    filter->discretization = discretization;
    filter->velocity_variance = velocity_std * velocity_std;
    /* Default position observation standard deviation is 0.001 output-shaft rad. */
    filter->position_variance = 0.001 * 0.001;
    filter->covariance[POSITION][POSITION] = filter->position_variance;
    filter->covariance[OMEGA][OMEGA] = filter->velocity_variance;
    filter->covariance[D][D] = inverse_inertia_variance;
    filter->covariance[E][E] = 100.0;
    filter->covariance[C][C] = inverse_inertia_variance;
    /* With zero variance and no process noise, the optional offset stays at zero. */
    filter->covariance[F][F] = estimate_load_offset ? filter->covariance[C][C] : 0.0;
    filter->min_velocity = fmax(0.05, 2.0 * velocity_resolution_rad_s);
    /* Require one torque quantization step of within-direction variation. */
    filter->min_torque_std = torque_resolution_nm;
    return true;
}

/* Compute A P A^T for both prediction and the Joseph covariance update. */
static void transform_covariance(covariance_matrix result, const covariance_matrix a,
                                 const covariance_matrix p)
{
    covariance_matrix intermediate = {0};
    unsigned int row;
    unsigned int col;
    unsigned int i;

    for (row = 0u; row < MECHANICAL_EKF_STATE_SIZE; row++) {
        for (col = 0u; col < MECHANICAL_EKF_STATE_SIZE; col++) {
            for (i = 0u; i < MECHANICAL_EKF_STATE_SIZE; i++) {
                intermediate[row][col] += a[row][i] * p[i][col];
            }
        }
    }
    for (row = 0u; row < MECHANICAL_EKF_STATE_SIZE; row++) {
        for (col = row; col < MECHANICAL_EKF_STATE_SIZE; col++) {
            double value = 0.0;

            for (i = 0u; i < MECHANICAL_EKF_STATE_SIZE; i++) {
                value += intermediate[row][i] * a[col][i];
            }
            result[row][col] = value;
            result[col][row] = value;
        }
    }
}

static bool correct_observation(mechanical_ekf *filter, unsigned int observed_state,
                                double measurement, double variance)
{
    const double innovation = measurement - filter->state[observed_state];
    const double residual_variance = filter->covariance[observed_state][observed_state] + variance;
    covariance_matrix correction = {0};
    covariance_matrix corrected;
    double gain[MECHANICAL_EKF_STATE_SIZE];

    if (!isfinite(residual_variance) || residual_variance <= 0.0 || !isfinite(innovation)) {
        return false;
    }
    for (unsigned int i = 0u; i < MECHANICAL_EKF_STATE_SIZE; i++) {
        gain[i] = filter->covariance[i][observed_state] / residual_variance;
        filter->state[i] += gain[i] * innovation;
        if (!isfinite(filter->state[i])) {
            return false;
        }
        correction[i][i] = 1.0;
        correction[i][observed_state] -= gain[i];
    }
    filter->state[D] = fmax(filter->state[D], 1e-9);
    filter->state[E] = fmax(filter->state[E], 0.0);
    filter->state[C] = fmax(filter->state[C], 0.0);

    transform_covariance(corrected, correction, filter->covariance);
    for (unsigned int i = 0u; i < MECHANICAL_EKF_STATE_SIZE; i++) {
        for (unsigned int j = 0u; j < MECHANICAL_EKF_STATE_SIZE; j++) {
            corrected[i][j] += gain[i] * variance * gain[j];
        }
    }
    memcpy(filter->covariance, corrected, sizeof(corrected));
    return true;
}

static bool update_state(mechanical_ekf *filter, double dt, double torque,
                         double direction, double velocity_measurement, double position_measurement)
{
    const double omega = filter->state[OMEGA];
    const double d = filter->state[D];
    const double e = filter->state[E];
    const double c = filter->state[C];
    const double f = filter->state[F];
    const double drive = d * torque - c * direction - f;
    double decay = 1.0 - dt * e;
    double input_gain = dt;
    double damping_gradient = -dt * omega;
    double position_velocity_gain = filter->use_position ? dt : 0.0;
    double position_input_gain = 0.0;
    double position_damping_gradient = 0.0;
    double predicted_velocity;

    if (filter->discretization == MECHANICAL_EKF_EXPONENTIAL) {
        const double z = e * dt;
        double input_gain_derivative;

        decay = exp(-z);
        /* h = (1 - exp(-e dt)) / e. Use its series near zero for h and dh/de. */
        if (z < 1e-4) {
            input_gain = dt * (1.0 - z / 2.0 + z * z / 6.0 - z * z * z / 24.0);
            input_gain_derivative = dt * dt * (-0.5 + z / 3.0 - z * z / 8.0);
        } else {
            input_gain = -expm1(-z) / e;
            input_gain_derivative = (dt * decay - input_gain) / e;
        }
        predicted_velocity = decay * omega + input_gain * drive;
        damping_gradient = -dt * decay * omega + input_gain_derivative * drive;

        if (filter->use_position) {
            double position_gain_derivative;

            /* g = (dt - h) / e is the integrated drive gain for position. */
            position_velocity_gain = input_gain;
            if (z < 1e-4) {
                position_input_gain = dt * dt * (0.5 - z / 6.0 + z * z / 24.0 - z * z * z / 120.0);
                position_gain_derivative = dt * dt * dt * (-1.0 / 6.0 + z / 12.0 - z * z / 40.0);
            } else {
                position_input_gain = (dt - input_gain) / e;
                position_gain_derivative = (-input_gain_derivative - position_input_gain) / e;
            }
            position_damping_gradient = input_gain_derivative * omega + position_gain_derivative * drive;
        }
    } else {
        predicted_velocity = omega + dt * (d * torque - e * omega - c * direction - f);
    }

    const double predicted_position = filter->state[POSITION] +
        position_velocity_gain * omega + position_input_gain * drive;
    const double innovation = velocity_measurement - predicted_velocity;
    const double position_innovation = position_measurement - predicted_position;
    const covariance_matrix transition = {
        {1.0, position_velocity_gain, position_input_gain * torque, position_damping_gradient,
         -position_input_gain * direction, -position_input_gain},
        {0.0, decay, input_gain * torque, damping_gradient, -input_gain * direction, -input_gain},
        {0.0, 0.0, 1.0, 0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0, 1.0, 0.0, 0.0},
        {0.0, 0.0, 0.0, 0.0, 1.0, 0.0},
        {0.0, 0.0, 0.0, 0.0, 0.0, 1.0},
    };
    covariance_matrix predicted;

    transform_covariance(predicted, transition, filter->covariance);
    /* Integrate angular-acceleration process noise into both motion states. */
    predicted[OMEGA][OMEGA] += 0.25 * dt;
    if (filter->use_position) {
        predicted[POSITION][POSITION] += 0.25 * dt * dt * dt / 3.0;
        predicted[POSITION][OMEGA] += 0.25 * dt * dt / 2.0;
        predicted[OMEGA][POSITION] += 0.25 * dt * dt / 2.0;
    }
    filter->state[OMEGA] = predicted_velocity;
    filter->state[POSITION] = predicted_position;
    memcpy(filter->covariance, predicted, sizeof(predicted));

    /* The two scalar Joseph updates use diagonal position/velocity measurement noise. */
    if (!correct_observation(filter, OMEGA, velocity_measurement, filter->velocity_variance)) {
        return false;
    }
    if (filter->use_position &&
        !correct_observation(filter, POSITION, position_measurement, filter->position_variance)) {
        return false;
    }
    filter->innovation_squared_sum += innovation * innovation;
    if (filter->use_position) {
        filter->position_innovation_squared_sum += position_innovation * position_innovation;
    }
    return true;
}

static void record_excitation(mechanical_ekf *filter)
{
    mechanical_ekf_excitation *segment = filter->last_velocity > 0.0 ? &filter->forward : &filter->reverse;
    const double velocity_delta = filter->last_velocity - segment->velocity_mean;
    const double torque_delta = filter->last_torque - segment->torque_mean;

    filter->updates++;
    segment->count++;
    segment->velocity_mean += velocity_delta / segment->count;
    segment->torque_mean += torque_delta / segment->count;
    segment->velocity_m2 += velocity_delta * (filter->last_velocity - segment->velocity_mean);
    segment->torque_m2 += torque_delta * (filter->last_torque - segment->torque_mean);
    segment->velocity_torque_sum += velocity_delta * (filter->last_torque - segment->torque_mean);
}

static void update_sample(mechanical_ekf *filter, uint64_t time_us,
                          double velocity_rad_s, double torque_nm, double position_rad, bool use_position)
{
    if (filter->failed || !isfinite(velocity_rad_s) || !isfinite(torque_nm) ||
        (use_position && !isfinite(position_rad))) {
        return;
    }
    if (filter->have_sample && use_position != filter->use_position) {
        filter->failed = true;
        return;
    }
    if (filter->have_sample && time_us <= filter->last_time_us) {
        return;
    }

    filter->use_position = use_position;
    if (!filter->have_sample || time_us - filter->last_time_us > MAX_GAP_US ||
        fabs(velocity_rad_s) < filter->min_velocity ||
        fabs(filter->last_velocity) < filter->min_velocity ||
        ((velocity_rad_s < 0.0) != (filter->last_velocity < 0.0))) {
        /* Restart motion prediction after gaps and around static friction or a reversal. */
        for (unsigned int i = 0u; i < MECHANICAL_EKF_STATE_SIZE; i++) {
            filter->covariance[i][OMEGA] = 0.0;
            filter->covariance[OMEGA][i] = 0.0;
            if (use_position) {
                filter->covariance[i][POSITION] = 0.0;
                filter->covariance[POSITION][i] = 0.0;
            }
        }
        filter->covariance[OMEGA][OMEGA] = filter->velocity_variance;
        filter->state[OMEGA] = velocity_rad_s;
        if (use_position) {
            filter->covariance[POSITION][POSITION] = filter->position_variance;
            filter->state[POSITION] = position_rad;
        }
        if (filter->have_sample) {
            filter->skipped_intervals++;
        }
    } else if (update_state(filter, (time_us - filter->last_time_us) / 1000000.0,
                            filter->last_torque, filter->last_velocity > 0.0 ? 1.0 : -1.0,
                            velocity_rad_s, position_rad)) {
        record_excitation(filter);
    } else {
        filter->failed = true;
    }

    filter->have_sample = true;
    filter->last_time_us = time_us;
    filter->last_velocity = velocity_rad_s;
    filter->last_torque = torque_nm;
}

void mechanical_ekf_update(mechanical_ekf *filter, uint64_t time_us,
                           double velocity_rad_s, double torque_nm)
{
    update_sample(filter, time_us, velocity_rad_s, torque_nm, 0.0, false);
}

void mechanical_ekf_update_position(mechanical_ekf *filter, uint64_t time_us, double position_rad,
                                    double velocity_rad_s, double torque_nm)
{
    update_sample(filter, time_us, velocity_rad_s, torque_nm, position_rad, true);
}

bool mechanical_ekf_get_result(const mechanical_ekf *filter, mechanical_ekf_result *result)
{
    const double d = filter->state[D];
    const double sigma_d = sqrt(fmax(0.0, filter->covariance[D][D]));
    const double velocity_m2 = filter->forward.velocity_m2 + filter->reverse.velocity_m2;
    const double torque_m2 = filter->forward.torque_m2 + filter->reverse.torque_m2;
    const double cross = filter->forward.velocity_torque_sum + filter->reverse.velocity_torque_sum;

    /* Check variation within each direction, after removing direction-dependent offsets. */
    if (filter->failed || filter->updates < MIN_UPDATES || d <= fmax(1e-9, sigma_d) ||
        (filter->estimate_load_offset && (filter->forward.count == 0u || filter->reverse.count == 0u)) ||
        velocity_m2 < filter->min_velocity * filter->min_velocity * filter->updates ||
        torque_m2 < filter->min_torque_std * filter->min_torque_std * filter->updates ||
        cross * cross >= 0.98 * velocity_m2 * torque_m2) {
        return false;
    }

    result->inertia_kg_m2 = 1.0 / d;
    result->viscous_friction_nm_per_rad_s = filter->state[E] / d;
    result->coulomb_friction_nm = filter->state[C] / d;
    result->load_offset_nm = filter->state[F] / d;
    result->inertia_std_kg_m2 = sigma_d / d / d;
    result->speed_innovation_rms_rad_s = sqrt(filter->innovation_squared_sum / filter->updates);
    result->position_innovation_rms_rad = sqrt(filter->position_innovation_squared_sum / filter->updates);
    return true;
}
