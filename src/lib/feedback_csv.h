#ifndef FEEDBACK_CSV_H
#define FEEDBACK_CSV_H

#include <stddef.h>
#include <stdint.h>

#define FEEDBACK_CSV_LEGACY_HEADER "monotonic_us,velocity_rad_s,torque_nm"
#define FEEDBACK_CSV_HEADER FEEDBACK_CSV_LEGACY_HEADER ",position_rad"

typedef struct
{
    const char *path;
    size_t written;
    size_t dropped;
} feedback_csv_result;

/* Start and stop are called by the terminal thread. */
int feedback_csv_start(const char *directory, unsigned int index, size_t slot,
                       const char **path);
void feedback_csv_record(size_t slot, uint64_t monotonic_us, float velocity, float torque,
                         float position_rad);
/* Return 1 if a recording was saved, 0 if idle, or -1 on error with errno set. */
int feedback_csv_stop(feedback_csv_result *result);

#endif
