#include "mechanical_rls.h"

#include <math.h>
#include <string.h>

enum {
    INERTIA,
    VISCOUS_FRICTION,
    COULOMB_FRICTION,
    LOAD_OFFSET,
    MAX_GAP_US = 50000,
};

static const double min_velocity_rad_s = 0.05;

void mechanical_rls_init(mechanical_rls *fit, uint64_t window_duration_us, double forgetting_factor)
{
    memset(fit, 0, sizeof(*fit));
    fit->window_duration_us = window_duration_us;
    fit->forgetting_factor = forgetting_factor;
    fit->forgetting_scale = sqrt(forgetting_factor);
}

/* Append one observation with Givens rotations. The triangular factor keeps
 * the weighted least-squares problem in square-root form without a prior. */
static bool update_fit(mechanical_rls *fit, double row[MECHANICAL_RLS_PARAMETER_COUNT], double torque_nm)
{
    for (unsigned int i = 0u; i < MECHANICAL_RLS_PARAMETER_COUNT; i++) {
        fit->rhs[i] *= fit->forgetting_scale;
        for (unsigned int j = i; j < MECHANICAL_RLS_PARAMETER_COUNT; j++) {
            fit->upper[i][j] *= fit->forgetting_scale;
        }
    }

    for (unsigned int i = 0u; i < MECHANICAL_RLS_PARAMETER_COUNT; i++) {
        double diagonal = fit->upper[i][i];
        double pivot = hypot(diagonal, row[i]);
        double cosine;
        double sine;
        double rhs;

        if (!isfinite(pivot)) {
            return false;
        }
        if (row[i] == 0.0) {
            continue;
        }
        cosine = diagonal / pivot;
        sine = row[i] / pivot;
        fit->upper[i][i] = pivot;
        for (unsigned int j = i + 1u; j < MECHANICAL_RLS_PARAMETER_COUNT; j++) {
            double value = fit->upper[i][j];

            fit->upper[i][j] = cosine * value + sine * row[j];
            row[j] = cosine * row[j] - sine * value;
        }
        rhs = fit->rhs[i];
        fit->rhs[i] = cosine * rhs + sine * torque_nm;
        torque_nm = cosine * torque_nm - sine * rhs;
    }

    fit->weighted_residual_sum = fit->forgetting_factor * fit->weighted_residual_sum + torque_nm * torque_nm;
    fit->total_weight = fit->forgetting_factor * fit->total_weight + 1.0;
    return isfinite(fit->weighted_residual_sum);
}

static void start_window(mechanical_rls *fit, uint64_t time_us, double velocity_rad_s,
                         double position_rad)
{
    fit->window_start_us = time_us;
    fit->window_start_velocity_rad_s = velocity_rad_s;
    fit->window_start_position_rad = position_rad;
    fit->velocity_integral_rad = 0.0;
    fit->torque_integral_nm_s = 0.0;
}

static bool update_sample(mechanical_rls *fit, uint64_t time_us, double velocity_rad_s,
                          double torque_nm, double position_rad, bool use_position)
{
    if (!isfinite(velocity_rad_s) || !isfinite(torque_nm) ||
        (use_position && !isfinite(position_rad)) ||
        (fit->have_sample && (time_us < fit->last_time_us || use_position != fit->use_position))) {
        return false;
    }
    if (fit->have_sample && time_us == fit->last_time_us) {
        return true;
    }

    fit->use_position = use_position;
    if (!fit->have_sample || time_us - fit->last_time_us > MAX_GAP_US ||
        fabs(velocity_rad_s) < min_velocity_rad_s ||
        fabs(fit->last_velocity_rad_s) < min_velocity_rad_s ||
        ((velocity_rad_s < 0.0) != (fit->last_velocity_rad_s < 0.0))) {
        if (fit->have_sample) {
            fit->skipped_intervals++;
        }
        start_window(fit, time_us, velocity_rad_s, position_rad);
    } else {
        const double dt = (time_us - fit->last_time_us) / 1000000.0;
        const uint64_t window_us = time_us - fit->window_start_us;

        if (!use_position) {
            fit->velocity_integral_rad += (0.5 * fit->last_velocity_rad_s + 0.5 * velocity_rad_s) * dt;
        }
        fit->torque_integral_nm_s += (0.5 * fit->last_torque_nm + 0.5 * torque_nm) * dt;

        if (window_us >= fit->window_duration_us) {
            const double window_s = window_us / 1000000.0;
            const bool forward = velocity_rad_s > 0.0;

            /* Divide the integrated mechanical equation by the window duration. */
            double row[] = {
                (velocity_rad_s - fit->window_start_velocity_rad_s) / window_s,
                use_position ? (position_rad - fit->window_start_position_rad) / window_s :
                               fit->velocity_integral_rad / window_s,
                forward ? 1.0 : -1.0,
                1.0,
            };

            if (!update_fit(fit, row, fit->torque_integral_nm_s / window_s)) {
                return false;
            }
            if (forward) {
                fit->forward_windows++;
            } else {
                fit->reverse_windows++;
            }
            start_window(fit, time_us, velocity_rad_s, position_rad);
        }
    }

    fit->have_sample = true;
    fit->last_time_us = time_us;
    fit->last_velocity_rad_s = velocity_rad_s;
    fit->last_torque_nm = torque_nm;
    return true;
}

bool mechanical_rls_update(mechanical_rls *fit, uint64_t time_us, double velocity_rad_s, double torque_nm)
{
    return update_sample(fit, time_us, velocity_rad_s, torque_nm, 0.0, false);
}

bool mechanical_rls_update_position(mechanical_rls *fit, uint64_t time_us, double position_rad,
                                    double velocity_rad_s, double torque_nm)
{
    return update_sample(fit, time_us, velocity_rad_s, torque_nm, position_rad, true);
}

bool mechanical_rls_get_result(const mechanical_rls *fit, mechanical_rls_result *result)
{
    const double rank_tolerance = 1e-6;
    double estimate[MECHANICAL_RLS_PARAMETER_COUNT];

    if (fit->forward_windows == 0u || fit->reverse_windows == 0u ||
        fit->forward_windows + fit->reverse_windows < MECHANICAL_RLS_PARAMETER_COUNT) {
        return false;
    }

    for (int i = MECHANICAL_RLS_PARAMETER_COUNT - 1; i >= 0; i--) {
        double diagonal = fit->upper[i][i];
        double column_norm = diagonal;
        double value = fit->rhs[i];

        for (int j = 0; j < i; j++) {
            column_norm = hypot(column_norm, fit->upper[j][i]);
        }
        if (diagonal == 0.0 || diagonal <= rank_tolerance * column_norm) {
            return false;
        }
        for (int j = i + 1; j < MECHANICAL_RLS_PARAMETER_COUNT; j++) {
            value -= fit->upper[i][j] * estimate[j];
        }
        estimate[i] = value / diagonal;
        if (!isfinite(estimate[i])) {
            return false;
        }
    }

    result->inertia_kg_m2 = estimate[INERTIA];
    result->viscous_friction_nm_per_rad_s = estimate[VISCOUS_FRICTION];
    result->coulomb_friction_nm = estimate[COULOMB_FRICTION];
    result->load_offset_nm = estimate[LOAD_OFFSET];
    result->torque_residual_rms_nm = sqrt(fit->weighted_residual_sum / fit->total_weight);
    return true;
}
