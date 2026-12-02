/* Estimate rotary joint parameters from previously recorded MIT feedback. */
#include "lib/mechanical_ekf.h"
#include "lib/feedback_csv.h"
#include "lib/feedback_csv_reader.h"

#include <ctype.h>
#include <errno.h>
#include <getopt.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double default_torque_resolution_nm = 160.0 / 4095.0;

static int estimate_from_csv(FILE *input, const char *path, bool estimate_load_offset,
                             mechanical_ekf_discretization discretization, double initial_inertia_kg_m2,
                             double min_torque_std_nm)
{
    /* 70 model MIT feedback uses 12-bit values over ±45 rad/s and ±80 N·m. */
    const double velocity_resolution = 90.0 / 4095.0;
    mechanical_ekf filter;
    mechanical_ekf_result result;
    feedback_csv_reader reader = { .input = input, .path = path };
    feedback_sample sample;
    int read_status;

    if (!mechanical_ekf_init(&filter, velocity_resolution, default_torque_resolution_nm, estimate_load_offset,
                             discretization, initial_inertia_kg_m2)) {
        fprintf(stderr, "identify: initial inertia must be positive, finite and within numerical range\n");
        return 1;
    }
    filter.min_torque_std = min_torque_std_nm;
    while ((read_status = feedback_csv_read_sample(&reader, &sample)) > 0) {
        if (sample.has_position) {
            mechanical_ekf_update_position(&filter, sample.time_us, sample.position_rad,
                                            sample.velocity_rad_s, sample.torque_nm);
        } else {
            mechanical_ekf_update(&filter, sample.time_us, sample.velocity_rad_s, sample.torque_nm);
        }
        if (filter.failed) {
            fprintf(stderr, "%s:%u: EKF numerical error\n", path, reader.line_no);
            return 1;
        }
    }
    if (read_status < 0) {
        return 1;
    }
    if (!mechanical_ekf_get_result(&filter, &result)) {
        if (estimate_load_offset && (filter.forward.count == 0u || filter.reverse.count == 0u)) {
            fprintf(stderr, "identify: estimating T0 requires positive and negative speed intervals\n");
        }
        fprintf(stderr, "identify: insufficient excitation (updates=%u skipped=%u forward=%u reverse=%u)\n",
                filter.updates, filter.skipped_intervals, filter.forward.count, filter.reverse.count);
        return 1;
    }

    printf("J_kg_m2=%.8g B_Nm_per_rad_s=%.8g Cm_Nm=%.8g T0_Nm=%.8g\n",
           result.inertia_kg_m2, result.viscous_friction_nm_per_rad_s,
           result.coulomb_friction_nm, result.load_offset_nm);
    printf("J_std_kg_m2=%.6g speed_innovation_rms_rad_s=%.6g updates=%u skipped=%u forward=%u reverse=%u\n",
           result.inertia_std_kg_m2, result.speed_innovation_rms_rad_s,
           filter.updates, filter.skipped_intervals, filter.forward.count, filter.reverse.count);
    if (filter.use_position) {
        printf("observations=position_velocity position_innovation_rms_rad=%.6g\n",
               result.position_innovation_rms_rad);
    }
    return 0;
}

static const double default_initial_inertia_kg_m2 = 0.0137351;

static void print_usage(FILE *stream, const char *program)
{
    fprintf(stream, "usage: %s [--estimate-t0] [--discretization euler|exponential]\n"
                    "       [--initial-inertia KG_M2] [--min-torque-std NM] <feedback.csv|->\n", program);
    fprintf(stream, "CSV columns: " FEEDBACK_CSV_HEADER "\n");
    fprintf(stream, "Legacy CSV: " FEEDBACK_CSV_LEGACY_HEADER "\n");
    fprintf(stream, "Position is optional and must be continuous in output-shaft radians.\n");
    fprintf(stream, "--estimate-t0 also fits a constant load offset and requires both directions.\n");
    fprintf(stream, "--discretization selects forward Euler (default) or exponential.\n");
    fprintf(stream, "--initial-inertia sets J0 in kg*m^2 (default: %.7g).\n",
            default_initial_inertia_kg_m2);
    fprintf(stream, "--min-torque-std sets the minimum within-direction torque standard deviation\n");
    fprintf(stream, "                 in N*m (default: %.8g).\n", default_torque_resolution_nm);
}

int main(int argc, char **argv)
{
    static const struct option options[] = {
        {"help", no_argument, NULL, 'h'},
        {"estimate-t0", no_argument, NULL, 't'},
        {"discretization", required_argument, NULL, 'd'},
        {"initial-inertia", required_argument, NULL, 'j'},
        {"min-torque-std", required_argument, NULL, 'm'},
        {NULL, 0, NULL, 0},
    };
    mechanical_ekf_discretization discretization = MECHANICAL_EKF_EULER;
    double initial_inertia_kg_m2 = default_initial_inertia_kg_m2;
    double min_torque_std_nm = default_torque_resolution_nm;
    bool estimate_load_offset = false;
    const char *path;
    FILE *input;
    int option;
    int status;

    while ((option = getopt_long(argc, argv, "h", options, NULL)) != -1) {
        switch (option) {
        case 'h':
            print_usage(stdout, argv[0]);
            return 0;
        case 't':
            estimate_load_offset = true;
            break;
        case 'd':
            if (strcmp(optarg, "euler") == 0) {
                discretization = MECHANICAL_EKF_EULER;
            } else if (strcmp(optarg, "exponential") == 0) {
                discretization = MECHANICAL_EKF_EXPONENTIAL;
            } else {
                fprintf(stderr, "identify: --discretization must be euler or exponential\n");
                return 1;
            }
            break;
        case 'j': {
            char *end;

            errno = 0;
            initial_inertia_kg_m2 = strtod(optarg, &end);
            while (isspace((unsigned char)*end)) {
                end++;
            }
            if (end == optarg || errno != 0 || *end != '\0' ||
                !isfinite(initial_inertia_kg_m2) || initial_inertia_kg_m2 <= 0.0) {
                fprintf(stderr, "identify: --initial-inertia must be a positive finite value in kg*m^2\n");
                return 1;
            }
            break;
        }
        case 'm': {
            char *end;

            errno = 0;
            min_torque_std_nm = strtod(optarg, &end);
            while (isspace((unsigned char)*end)) {
                end++;
            }
            if (end == optarg || errno != 0 || *end != '\0' ||
                !isfinite(min_torque_std_nm) || min_torque_std_nm < 0.0) {
                fprintf(stderr, "identify: --min-torque-std must be a non-negative finite value in N*m\n");
                return 1;
            }
            break;
        }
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
    status = estimate_from_csv(input, path, estimate_load_offset, discretization, initial_inertia_kg_m2,
                               min_torque_std_nm);
    if (input != stdin) {
        fclose(input);
    }
    return status;
}
