#include "feedback_csv_reader.h"
#include "feedback_csv.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static char *skip_space(char *text)
{
    while (isspace((unsigned char)*text)) {
        text++;
    }
    return text;
}

static bool parse_number(char **text, double *number)
{
    char *start = skip_space(*text);
    char *end;

    errno = 0;
    *number = strtod(start, &end);
    if (start == end || errno != 0 || !isfinite(*number)) {
        return false;
    }
    *text = skip_space(end);
    return true;
}

static bool parse_sample(char *text, feedback_sample *sample, bool has_acceleration)
{
    char *end;
    unsigned long long time_us;

    memset(sample, 0, sizeof(*sample));
    if (!isdigit((unsigned char)*text)) {
        return false;
    }
    errno = 0;
    time_us = strtoull(text, &end, 10);
    text = skip_space(end);
    if (errno != 0 || time_us > UINT64_MAX || *text != ',') {
        return false;
    }
    sample->time_us = (uint64_t)time_us;
    text++;
    if (!parse_number(&text, &sample->velocity_rad_s) || *text != ',') {
        return false;
    }
    text++;
    if (has_acceleration) {
        /* The postprocessing column is optional at data gaps and is not used
         * by the existing EKF/RLS estimators. Validate and skip it. */
        char *start = skip_space(text);
        if (*start != ',') {
            char *acceleration_end;
            errno = 0;
            double acceleration = strtod(start, &acceleration_end);
            if (start == acceleration_end || errno != 0 || isinf(acceleration)) return false;
            start = skip_space(acceleration_end);
        }
        if (*start != ',') return false;
        text = start + 1;
    }
    if (!parse_number(&text, &sample->torque_nm)) {
        return false;
    }
    if (*text == ',') {
        text++;
        if (!parse_number(&text, &sample->position_rad)) {
            return false;
        }
        sample->has_position = true;
    }
    return *text == '\0';
}

int feedback_csv_read_sample(feedback_csv_reader *reader, feedback_sample *sample)
{
    char line[256];

    while (fgets(line, sizeof(line), reader->input) != NULL) {
        char *text = skip_space(line);
        unsigned int columns;

        reader->line_no++;
        if (strchr(line, '\n') == NULL && !feof(reader->input)) {
            fprintf(stderr, "%s:%u: CSV line is too long\n", reader->path, reader->line_no);
            return -1;
        }
        if (*text == '\0' || *text == '#') {
            continue;
        }
        text[strcspn(text, "\r\n")] = '\0';
        if (!reader->have_sample && strcmp(text, FEEDBACK_CSV_HEADER) == 0) {
            reader->columns = 4u;
            reader->has_acceleration_column = false;
            continue;
        }
        if (!reader->have_sample && strcmp(text, FEEDBACK_CSV_LEGACY_HEADER) == 0) {
            reader->columns = 3u;
            reader->has_acceleration_column = false;
            continue;
        }
        if (!reader->have_sample && (strcmp(text, FEEDBACK_CSV_ACCELERATION_HEADER) == 0 ||
                                    strcmp(text, FEEDBACK_CSV_LEGACY_ACCELERATION_HEADER) == 0)) {
            reader->has_acceleration_column = true;
            reader->columns = strcmp(text, FEEDBACK_CSV_ACCELERATION_HEADER) == 0 ? 5u : 4u;
            continue;
        }
        if (!parse_sample(text, sample, reader->has_acceleration_column)) {
            fprintf(stderr, "%s:%u: expected " FEEDBACK_CSV_HEADER
                            " or " FEEDBACK_CSV_LEGACY_HEADER "\n", reader->path, reader->line_no);
            return -1;
        }
        columns = (sample->has_position ? 4u : 3u) + (reader->has_acceleration_column ? 1u : 0u);
        if (reader->columns != 0u && reader->columns != columns) {
            fprintf(stderr, "%s:%u: inconsistent CSV column count\n", reader->path, reader->line_no);
            return -1;
        }
        if (reader->have_sample && sample->time_us < reader->last_time_us) {
            fprintf(stderr, "%s:%u: timestamps must be in ascending order\n", reader->path, reader->line_no);
            return -1;
        }
        reader->columns = columns;
        reader->have_sample = true;
        reader->last_time_us = sample->time_us;
        return 1;
    }

    if (ferror(reader->input)) {
        perror(reader->path);
        return -1;
    }
    return 0;
}
