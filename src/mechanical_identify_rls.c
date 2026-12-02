/* Estimate rotary joint parameters from recorded MIT feedback with windowed RLS. */
#include "lib/feedback_csv.h"
#include "lib/feedback_csv_reader.h"
#include "lib/mechanical_rls.h"

#include <ctype.h>
#include <errno.h>
#include <getopt.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
    DEFAULT_WINDOW_MS = 100,
};

static const double default_forgetting_factor = 1.0;

static int estimate_from_csv(FILE *input, const char *path, uint64_t window_ms, double forgetting_factor)
{
    feedback_csv_reader reader = { .input = input, .path = path };
    mechanical_rls fit;
    mechanical_rls_result result;
    feedback_sample sample;
    int read_status;

    mechanical_rls_init(&fit, window_ms * 1000u, forgetting_factor);
    while ((read_status = feedback_csv_read_sample(&reader, &sample)) > 0) {
        bool updated = sample.has_position ?
            mechanical_rls_update_position(&fit, sample.time_us, sample.position_rad,
                                            sample.velocity_rad_s, sample.torque_nm) :
            mechanical_rls_update(&fit, sample.time_us, sample.velocity_rad_s, sample.torque_nm);

        if (!updated) {
            fprintf(stderr, "%s:%u: RLS numerical error\n", path, reader.line_no);
            return 1;
        }
    }
    if (read_status < 0) {
        return 1;
    }
    if (!mechanical_rls_get_result(&fit, &result)) {
        if (fit.forward_windows == 0u || fit.reverse_windows == 0u) {
            fprintf(stderr, "identify_rls: estimating T0 requires windows in both directions\n");
        }
        fprintf(stderr, "identify_rls: insufficient excitation (forward_windows=%u reverse_windows=%u skipped=%u)\n",
                fit.forward_windows, fit.reverse_windows, fit.skipped_intervals);
        return 1;
    }

    printf("J_kg_m2=%.8g B_Nm_per_rad_s=%.8g Cm_Nm=%.8g T0_Nm=%.8g\n",
           result.inertia_kg_m2, result.viscous_friction_nm_per_rad_s,
           result.coulomb_friction_nm, result.load_offset_nm);
    printf("torque_residual_rms_Nm=%.6g forward_windows=%u reverse_windows=%u skipped=%u "
           "window_ms=%llu forgetting_factor=%.8g\n",
           result.torque_residual_rms_nm, fit.forward_windows, fit.reverse_windows, fit.skipped_intervals,
           (unsigned long long)window_ms, forgetting_factor);
    if (fit.use_position) {
        printf("velocity_source=position_delta\n");
    }
    if (result.inertia_kg_m2 <= 0.0 || result.viscous_friction_nm_per_rad_s < 0.0 ||
        result.coulomb_friction_nm < 0.0) {
        fprintf(stderr, "identify_rls: fitted J, B or Cm is outside its physical range\n");
    }
    return 0;
}

static void print_usage(FILE *stream, const char *program)
{
    fprintf(stream, "usage: %s [--window-ms MS] [--forgetting-factor LAMBDA] <feedback.csv|->\n", program);
    fprintf(stream, "CSV columns: " FEEDBACK_CSV_HEADER "\n");
    fprintf(stream, "Legacy CSV: " FEEDBACK_CSV_LEGACY_HEADER "\n");
    fprintf(stream, "Position is optional and must be continuous in output-shaft radians.\n");
    fprintf(stream, "--window-ms sets the minimum integration window duration (default: %u ms).\n",
            (unsigned int)DEFAULT_WINDOW_MS);
    fprintf(stream, "--forgetting-factor sets the weight decay per accepted window (0 < lambda <= 1, default: %g).\n",
            default_forgetting_factor);
}

int main(int argc, char **argv)
{
    static const struct option options[] = {
        {"help", no_argument, NULL, 'h'},
        {"window-ms", required_argument, NULL, 'w'},
        {"forgetting-factor", required_argument, NULL, 'f'},
        {NULL, 0, NULL, 0},
    };
    uint64_t window_ms = DEFAULT_WINDOW_MS;
    double forgetting_factor = default_forgetting_factor;
    const char *path;
    FILE *input;
    int option;
    int status;

    while ((option = getopt_long(argc, argv, "h", options, NULL)) != -1) {
        char *end;

        switch (option) {
        case 'h':
            print_usage(stdout, argv[0]);
            return 0;
        case 'w': {
            unsigned long long value;

            errno = 0;
            value = strtoull(optarg, &end, 10);
            if (!isdigit((unsigned char)*optarg) || errno != 0 || *end != '\0' ||
                value == 0u || value > UINT64_MAX / 1000u) {
                fprintf(stderr, "identify_rls: --window-ms must be a positive integer within range\n");
                return 1;
            }
            window_ms = (uint64_t)value;
            break;
        }
        case 'f':
            errno = 0;
            forgetting_factor = strtod(optarg, &end);
            if (end == optarg || errno != 0 || *end != '\0' || !isfinite(forgetting_factor) ||
                forgetting_factor <= 0.0 || forgetting_factor > 1.0) {
                fprintf(stderr, "identify_rls: --forgetting-factor must be greater than 0 and at most 1\n");
                return 1;
            }
            break;
        default:
            print_usage(stderr, argv[0]);
            return 1;
        }
    }
    if (argc - optind != 1) {
        print_usage(stderr, argv[0]);
        return 1;
    }

    path = argv[optind];
    input = strcmp(path, "-") == 0 ? stdin : fopen(path, "r");
    if (input == NULL) {
        perror(path);
        return 1;
    }
    status = estimate_from_csv(input, path, window_ms, forgetting_factor);
    if (input != stdin) {
        fclose(input);
    }
    return status;
}
