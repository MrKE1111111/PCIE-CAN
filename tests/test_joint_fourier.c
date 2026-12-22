#include "joint_fourier.h"
#include "joint_fourier_csv.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define CHECK(test) do { if (!(test)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #test); exit(1); \
} } while (0)

static void test_count(size_t count)
{
    double *memory = calloc(count * 17u, sizeof(*memory));
    joint_motion_limit *limits = calloc(count, sizeof(*limits));
    double *initial = memory, *offset = initial + count;
    double *sine = offset + count, *cosine = sine + 3u * count;
    double *q = cosine + 3u * count, *v = q + count, *a = v + count;
    double *qm = a + count, *vm = qm + count, *am = vm + count;
    double *qp = am + count, *vp = qp + count, *ap = vp + count;
    joint_fourier plan;
    joint_fourier_sample_info info;
    size_t bad;

    CHECK(memory != NULL && limits != NULL);
    for (size_t i = 0u; i < count; i++) {
        initial[i] = 0.1 * i;
        offset[i] = initial[i] + 0.03;
        sine[3u*i] = 0.01 * (i + 1.0) / count;
        cosine[3u*i] = -0.015;
        sine[3u*i+1u] = -0.006;
        cosine[3u*i+1u] = 0.004;
        sine[3u*i+2u] = 0.002;
        cosine[3u*i+2u] = 0.001;
        limits[i] = (joint_motion_limit){-3, 3, 0.5, 1};
    }
    CHECK(joint_fourier_init(&plan, count, 3u, initial, offset, sine, cosine,
                              4.0, 2.0, 2u, limits, &bad) == 0);
    CHECK(joint_fourier_sample(&plan, -1.0, q, v, a, &info) == 0);
    CHECK(info.stage == JOINT_FOURIER_RAMP_IN);
    for (size_t i = 0u; i < count; i++) {
        CHECK(q[i] == initial[i] && v[i] == 0.0 && a[i] == 0.0);
    }
    /* Compare q,dq,ddq against independent analytic values in the periodic part. */
    CHECK(joint_fourier_sample(&plan, 2.5, q, v, a, &info) == 0);
    CHECK(info.stage == JOINT_FOURIER_PERIODIC && info.completed_periods == 0u);
    for (size_t i = 0u; i < count; i++) {
        double eq = offset[i], ev = 0.0, ea = 0.0;
        for (size_t k = 0u; k < 3u; k++) {
            double frequency = (k + 1u) * acos(-1.0) / 2.0;
            double sn = sin(frequency * 0.5), cs = cos(frequency * 0.5);
            double value = sine[3u*i+k] * sn + cosine[3u*i+k] * cs;
            eq += value;
            ev += frequency * (sine[3u*i+k] * cs - cosine[3u*i+k] * sn);
            ea -= frequency * frequency * value;
        }
        CHECK(fabs(q[i] - eq) < 1e-12 && fabs(v[i] - ev) < 1e-12 && fabs(a[i] - ea) < 1e-12);
    }
    CHECK(joint_fourier_sample(&plan, 6.5, qp, vp, ap, &info) == 0);
    CHECK(info.completed_periods == 1u);
    for (size_t i = 0u; i < count; i++) {
        CHECK(fabs(qp[i] - q[i]) < 1e-12 && fabs(vp[i] - v[i]) < 1e-12 && fabs(ap[i] - a[i]) < 1e-12);
    }
    /* Numerical derivatives include both product-rule terms in both ramps. */
    for (double t = 0.01; t < 11.99; t += 0.037) {
        const double h = 1e-4;
        CHECK(joint_fourier_sample(&plan, t, q, v, a, NULL) == 0);
        CHECK(joint_fourier_sample(&plan, t-h, qm, vm, am, NULL) == 0);
        CHECK(joint_fourier_sample(&plan, t+h, qp, vp, ap, NULL) == 0);
        for (size_t i = 0u; i < count; i++) {
            CHECK(fabs((qp[i]-qm[i])/(2*h) - v[i]) < 1e-7);
            CHECK(fabs((vp[i]-vm[i])/(2*h) - a[i]) < 1e-7);
            CHECK(q[i] >= limits[i].position_min && q[i] <= limits[i].position_max);
            CHECK(fabs(v[i]) <= limits[i].velocity_max && fabs(a[i]) <= limits[i].acceleration_max);
        }
    }
    const double boundaries[] = {0, 2, 6, 10, 12};
    for (size_t n = 0u; n < sizeof(boundaries)/sizeof(boundaries[0]); n++) {
        CHECK(joint_fourier_sample(&plan, boundaries[n]-1e-6, qm, vm, am, NULL) == 0);
        CHECK(joint_fourier_sample(&plan, boundaries[n]+1e-6, qp, vp, ap, NULL) == 0);
        for (size_t i = 0u; i < count; i++) {
            CHECK(fabs(qp[i]-qm[i]) < 1e-6);
            CHECK(fabs(vp[i]-vm[i]) < 1e-6);
            CHECK(fabs(ap[i]-am[i]) < 1e-5);
        }
    }
    CHECK(joint_fourier_sample(&plan, 10.5, q, v, a, &info) == 0);
    CHECK(info.stage == JOINT_FOURIER_RAMP_OUT && info.completed_periods == 2u);
    CHECK(joint_fourier_sample(&plan, 12000, q, v, a, &info) == 0);
    CHECK(info.stage == JOINT_FOURIER_HOLD && info.completed_periods == 2u);
    for (size_t i = 0u; i < count; i++) {
        CHECK(fabs(q[i] - (offset[i]-0.01)) < 1e-12 && v[i] == 0.0 && a[i] == 0.0);
    }
    CHECK(joint_fourier_init(&plan, count, 3u, initial, offset, sine, cosine,
                              4.0, 2.0, 0u, limits, NULL) == 0);
    CHECK(joint_fourier_sample(&plan, 4000002.5, qp, vp, ap, &info) == 0);
    CHECK(info.stage == JOINT_FOURIER_PERIODIC && info.completed_periods == 1000000u);
    CHECK(joint_fourier_sample(&plan, 2.5, q, v, a, NULL) == 0);
    for (size_t i = 0u; i < count; i++) CHECK(fabs(qp[i]-q[i]) < 1e-9);
    free(limits);
    free(memory);
}

static void test_rejections(void)
{
    double initial = 0.0, offset = 0.0, sine = 0.01, cosine = 0.02;
    double q, v, a;
    joint_motion_limit limit = {-1, 1, 0.5, 1};
    joint_fourier plan, saved;
    size_t bad;

    CHECK(joint_fourier_init(&plan, 1u, 1u, &initial, &offset, &sine, &cosine, 4, 2, 1, &limit, &bad) == 0);
    saved = plan;
    for (int kind = 0; kind < 8; kind++) {
        joint_motion_limit l = limit;
        double mean = offset, sn = sine, start = initial;
        double period = 4, ramp = 2;
        if (kind == 0) mean = 0.99;
        if (kind == 1) sn = NAN;
        if (kind == 2) start = 2;
        if (kind == 3) l.velocity_max = 0.001;
        if (kind == 4) l.acceleration_max = 0.001;
        if (kind == 5) ramp = 0.001;
        if (kind == 6) period = 0.001;
        if (kind == 7) l.position_min = NAN;
        CHECK(joint_fourier_init(&plan, 1, 1, &start, &mean, &sn, &cosine, period, ramp, 1, &l, &bad) != 0);
        CHECK(bad == 0u && memcmp(&plan, &saved, sizeof(plan)) == 0);
    }
    CHECK(joint_fourier_init(&plan, 0, 1, &initial, &offset, &sine, &cosine, 4, 2, 1, &limit, &bad) != 0);
    CHECK(joint_fourier_init(&plan, 1, 0, &initial, &offset, &sine, &cosine, 4, 2, 1, &limit, &bad) != 0);
    CHECK(joint_fourier_init(&plan, 1, 1, &initial, &offset, &sine, &cosine, 0, 2, 1, &limit, &bad) != 0);
    CHECK(joint_fourier_init(&plan, 1, 1, &initial, &offset, &sine, &cosine, 4, 0, 1, &limit, &bad) != 0);
    CHECK(joint_fourier_init(&plan, 1, 1, &initial, &offset, &sine, &cosine, DBL_MIN, DBL_MIN, 1, &limit, &bad) != 0);
    CHECK(joint_fourier_sample(&saved, NAN, &q, &v, &a, NULL) != 0);
    CHECK(joint_fourier_sample(NULL, 0, &q, &v, &a, NULL) != 0);
    CHECK(joint_fourier_sample(&saved, 0, NULL, &v, &a, NULL) != 0);
    /* All-zero harmonics retain a constant reference exactly. */
    sine = cosine = 0;
    CHECK(joint_fourier_init(&plan, 1, 1, &initial, &offset, &sine, &cosine, 4, 2, 0, &limit, NULL) == 0);
    CHECK(joint_fourier_sample(&plan, 5, &q, &v, &a, NULL) == 0 && q == 0 && v == 0 && a == 0);
}

static void write_text(const char *path, const char *text)
{
    FILE *file = fopen(path, "w");
    CHECK(file != NULL && fputs(text, file) >= 0 && fclose(file) == 0);
}

static void test_csv(void)
{
    char path[] = "/tmp/fourier-csv-XXXXXX";
    int fd = mkstemp(path);
    unsigned int indices[11];
    joint_fourier_profile p = {0};
    char error[256];
    const char *bad_files[] = {
        "", "index,offset_rad,a1_rad,b1_rad\n", "index,offset_rad,b1_rad,a1_rad\n110,0,0,0\n",
        "index,offset_rad,a1_rad,b1_rad\n99,0,0,0\n",
        "index,offset_rad,a1_rad,b1_rad\n110,0,0,0\n110,0,0,0\n",
        "index,offset_rad,a1_rad,b1_rad\n110,nan,0,0\n",
        "index,offset_rad,a1_rad,b1_rad\n110,0,inf,0\n",
        "index,offset_rad,a1_rad,b1_rad\n110,0,0,\n",
        "index,offset_rad,a1_rad,b1_rad\n110,0,0,0,\n",
        "index,offset_rad,a1_rad,b1_rad\n-1,0,0,0\n",
        "index,offset_rad,a1_rad,b1_rad\n0x6e,0,0,0\n",
    };
    CHECK(fd >= 0 && close(fd) == 0);
    for (size_t i = 0u; i < 11u; i++) indices[i] = 100u + i;
    write_text(path, "# comment\r\nindex,offset_rad,a1_rad,b1_rad,a2_rad,b2_rad\r\n"
                     "110,0.5,0.01,-0.02,0.03,0.04 # last member first\r\n100,0,0,0,0,0");
    CHECK(joint_fourier_profile_load(path, 11u, indices, &p, error, sizeof(error)) == 0);
    CHECK(p.count == 11u && p.harmonics == 2u && p.configured[10] && p.configured[0]);
    CHECK(p.offset[10] == 0.5 && p.sine[20] == 0.01 && p.cosine[21] == 0.04);
    for (size_t i = 1u; i < 10u; i++) {
        CHECK(!p.configured[i] && p.sine[2u*i] == 0 && p.cosine[2u*i+1u] == 0);
    }
    joint_fourier_profile_free(&p);
    for (size_t n = 0u; n < sizeof(bad_files)/sizeof(bad_files[0]); n++) {
        write_text(path, bad_files[n]);
        CHECK(joint_fourier_profile_load(path, 11u, indices, &p, error, sizeof(error)) != 0);
        CHECK(p.offset == NULL && error[0] != '\0');
    }
    /* Reject rows/headers above the documented harmonic bound. */
    FILE *file = fopen(path, "w");
    CHECK(file != NULL);
    fputs("index,offset_rad", file);
    for (size_t k = 1u; k <= 33u; k++) fprintf(file, ",a%zu_rad,b%zu_rad", k, k);
    fputs("\n", file);
    CHECK(fclose(file) == 0);
    CHECK(joint_fourier_profile_load(path, 11u, indices, &p, error, sizeof(error)) != 0);
    CHECK(unlink(path) == 0);
    CHECK(joint_fourier_profile_load(path, 11u, indices, &p, error, sizeof(error)) != 0);
}

int main(void)
{
    const size_t counts[] = {1, 3, 7, 11};
    for (size_t i = 0u; i < sizeof(counts)/sizeof(counts[0]); i++) test_count(counts[i]);
    test_rejections();
    test_csv();
    puts("joint_fourier: analytic/finite-difference derivatives, C2 joins, bounds, counts and CSV passed; no hardware");
    return 0;
}
