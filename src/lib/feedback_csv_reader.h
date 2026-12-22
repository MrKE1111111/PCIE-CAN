#ifndef FEEDBACK_CSV_READER_H
#define FEEDBACK_CSV_READER_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef struct
{
    uint64_t time_us;
    double velocity_rad_s;
    double torque_nm;
    double position_rad;
    bool has_position;
} feedback_sample;

typedef struct
{
    FILE *input;
    const char *path;
    unsigned int line_no;
    unsigned int columns;
    uint64_t last_time_us;
    bool have_sample;
    bool has_acceleration_column;
} feedback_csv_reader;

/* Return 1 for a sample, 0 for EOF, or -1 after reporting a read or format error. */
int feedback_csv_read_sample(feedback_csv_reader *reader, feedback_sample *sample);

#endif
