#include "joint_fourier.h"

#include <math.h>

static int fourier_shape_valid(const joint_fourier *p)
{
    return p != NULL && p->count > 0u && p->harmonics > 0u &&
           p->count <= SIZE_MAX / p->harmonics && p->initial != NULL &&
           p->offset != NULL && p->sine != NULL && p->cosine != NULL &&
           isfinite(p->period_s) && p->period_s > 0.0 &&
           isfinite(p->ramp_s) && p->ramp_s > 0.0 &&
           isfinite(2.0 * acos(-1.0) / p->period_s) &&
           isfinite(1.875 / p->ramp_s) &&
           isfinite((10.0 / sqrt(3.0) / p->ramp_s) / p->ramp_s) &&
           isfinite(p->repetitions * p->period_s + 2.0 * p->ramp_s);
}

int joint_fourier_init(joint_fourier *plan, size_t count, size_t harmonics,
                       const double *initial, const double *offset,
                       const double *sine, const double *cosine,
                       double period_s, double ramp_s, uint64_t repetitions,
                       const joint_motion_limit *limits, size_t *bad_joint)
{
    joint_fourier candidate = {count, harmonics, initial, offset, sine, cosine,
                               period_s, ramp_s, repetitions};
    double omega, weight_v, weight_a;

    if (bad_joint != NULL) {
        *bad_joint = count;
    }
    if (plan == NULL || limits == NULL || !fourier_shape_valid(&candidate)) {
        return -1;
    }
    omega = 2.0 * acos(-1.0) / period_s;
    weight_v = 1.875 / ramp_s;
    weight_a = (10.0 / sqrt(3.0) / ramp_s) / ramp_s;
    for (size_t i = 0u; i < count; i++) {
        const joint_motion_limit *l = &limits[i];
        double amplitude = 0.0, speed = 0.0, accel = 0.0, end = offset[i];
        double distance, bound_v, bound_a;

        for (size_t k = 0u; k < harmonics; k++) {
            size_t n = i * harmonics + k;
            double radius = hypot(sine[n], cosine[n]);
            double frequency = (k + 1.0) * omega;

            if (!isfinite(sine[n]) || !isfinite(cosine[n]) || !isfinite(radius) ||
                !isfinite(frequency)) {
                goto bad_member;
            }
            amplitude += radius;
            speed += frequency * radius;
            accel += frequency * frequency * radius;
            end += cosine[n];
        }
        /* |qF-anchor| <= |offset-anchor| + sum(hypot(a,b)). */
        distance = fabs(offset[i] - initial[i]);
        if (repetitions != 0u) {
            distance = fmax(distance, fabs(offset[i] - end));
        }
        distance += amplitude;
        bound_v = speed + weight_v * distance;
        bound_a = accel + 2.0 * weight_v * speed + weight_a * distance;
        if (!isfinite(initial[i]) || !isfinite(offset[i]) || !isfinite(end) ||
            !isfinite(amplitude) || !isfinite(distance) ||
            !isfinite(bound_v) || !isfinite(bound_a) ||
            !isfinite(l->position_min) || !isfinite(l->position_max) ||
            !isfinite(l->velocity_max) || !isfinite(l->acceleration_max) ||
            l->position_min >= l->position_max || l->velocity_max <= 0.0 ||
            l->acceleration_max <= 0.0 ||
            initial[i] < l->position_min || initial[i] > l->position_max ||
            offset[i] - amplitude < l->position_min ||
            offset[i] + amplitude > l->position_max ||
            bound_v > l->velocity_max || bound_a > l->acceleration_max) {
            goto bad_member;
        }
        continue;
bad_member:
        if (bad_joint != NULL) {
            *bad_joint = i;
        }
        return -1;
    }
    *plan = candidate;
    return 0;
}

static void fourier_weight(double s, double duration, double *w, double *v, double *a)
{
    *w = s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
    *v = 30.0 * s * s * (1.0 - s) * (1.0 - s) / duration;
    *a = (60.0 * s * (1.0 - s) * (1.0 - 2.0 * s) / duration) / duration;
}

int joint_fourier_sample(const joint_fourier *plan, double elapsed_s,
                         double *position, double *velocity, double *acceleration,
                         joint_fourier_sample_info *info)
{
    joint_fourier_sample_info result = {0};
    double t, periodic_t, run_s, phase, omega, w = 1.0, wv = 0.0, wa = 0.0;

    if (!fourier_shape_valid(plan) || !isfinite(elapsed_s) ||
        position == NULL || velocity == NULL || acceleration == NULL) {
        return -1;
    }
    t = fmax(0.0, elapsed_s);
    periodic_t = t - plan->ramp_s;
    run_s = plan->repetitions * plan->period_s;
    if (t < plan->ramp_s) {
        result.stage = JOINT_FOURIER_RAMP_IN;
        fourier_weight(t / plan->ramp_s, plan->ramp_s, &w, &wv, &wa);
    } else if (plan->repetitions == 0u || periodic_t < run_s) {
        result.stage = JOINT_FOURIER_PERIODIC;
    } else if (periodic_t < run_s + plan->ramp_s) {
        result.stage = JOINT_FOURIER_RAMP_OUT;
        periodic_t -= run_s;
        fourier_weight(periodic_t / plan->ramp_s, plan->ramp_s, &w, &wv, &wa);
        w = 1.0 - w;
        wv = -wv;
        wa = -wa;
    } else {
        result.stage = JOINT_FOURIER_HOLD;
        periodic_t = 0.0;
        w = 0.0;
    }
    if (result.stage == JOINT_FOURIER_RAMP_OUT || result.stage == JOINT_FOURIER_HOLD) {
        result.completed_periods = plan->repetitions;
    } else if (t >= plan->ramp_s) {
        double completed = floor(periodic_t / plan->period_s);
        result.completed_periods = completed >= (double)UINT64_MAX ? UINT64_MAX : (uint64_t)completed;
    }
    phase = fmod(periodic_t, plan->period_s);
    if (phase < 0.0) {
        phase += plan->period_s;
    }
    result.phase_s = phase;
    omega = 2.0 * acos(-1.0) / plan->period_s;
    for (size_t i = 0u; i < plan->count; i++) {
        double q = plan->offset[i], v = 0.0, a = 0.0, end = plan->offset[i];
        double anchor;

        for (size_t k = 0u; k < plan->harmonics; k++) {
            size_t n = i * plan->harmonics + k;
            double frequency = (k + 1.0) * omega;
            double angle = 2.0 * acos(-1.0) * (k + 1.0) * (phase / plan->period_s);
            double sn = sin(angle), cs = cos(angle);
            double value = plan->sine[n] * sn + plan->cosine[n] * cs;

            q += value;
            v += frequency * (plan->sine[n] * cs - plan->cosine[n] * sn);
            a -= frequency * frequency * value;
            end += plan->cosine[n];
        }
        anchor = result.stage == JOINT_FOURIER_RAMP_OUT || result.stage == JOINT_FOURIER_HOLD ?
                 end : plan->initial[i];
        position[i] = anchor + w * (q - anchor);
        velocity[i] = w * v + wv * (q - anchor);
        acceleration[i] = w * a + 2.0 * wv * v + wa * (q - anchor);
        if (!isfinite(position[i]) || !isfinite(velocity[i]) || !isfinite(acceleration[i])) {
            return -1;
        }
    }
    if (info != NULL) {
        *info = result;
    }
    return 0;
}
