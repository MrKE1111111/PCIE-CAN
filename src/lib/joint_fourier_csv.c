#include "joint_fourier_csv.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void joint_fourier_profile_free(joint_fourier_profile *profile)
{
    if (profile != NULL) {
        free(profile->offset);
        free(profile->sine);
        free(profile->cosine);
        free(profile->configured);
        memset(profile, 0, sizeof(*profile));
    }
}

static char *fourier_csv_trim(char *text)
{
    char *end;
    while (isspace((unsigned char)*text)) text++;
    end = text + strlen(text);
    while (end > text && isspace((unsigned char)end[-1])) *--end = '\0';
    return text;
}

static int fourier_csv_number(const char *text, double *number)
{
    char *end;
    errno = 0;
    *number = strtod(text, &end);
    return errno == 0 && end != text && *end == '\0' && isfinite(*number) ? 0 : -1;
}

int joint_fourier_profile_load(const char *path, size_t count, const unsigned int *indices,
                               joint_fourier_profile *out, char *error, size_t error_size)
{
    joint_fourier_profile p = {0};
    FILE *input = NULL;
    char line[16384];
    size_t line_no = 0u, rows = 0u, columns = 0u;
    const char *reason = "invalid arguments or allocation failure";

    if (path == NULL || count == 0u || indices == NULL || out == NULL) goto fail;
    for (size_t i = 0u; i < count; i++) {
        for (size_t j = 0u; j < i; j++) {
            if (indices[i] == indices[j]) {
                reason = "duplicate group index";
                goto fail;
            }
        }
    }
    input = fopen(path, "r");
    if (input == NULL) {
        reason = "cannot open coefficient CSV";
        goto fail;
    }
    while (fgets(line, sizeof(line), input) != NULL) {
        char *values[2u + 2u * JOINT_FOURIER_MAX_HARMONICS];
        char *cursor, *comment;
        size_t n = 0u;

        line_no++;
        reason = "line too long or too many harmonics";
        if (strchr(line, '\n') == NULL && !feof(input)) goto fail;
        comment = strchr(line, '#');
        if (comment != NULL) *comment = '\0';
        cursor = fourier_csv_trim(line);
        if (*cursor == '\0') continue;
        do {
            char *comma;
            if (n >= sizeof(values) / sizeof(values[0])) goto fail;
            comma = strchr(cursor, ',');
            if (comma != NULL) *comma = '\0';
            values[n++] = fourier_csv_trim(cursor);
            cursor = comma != NULL ? comma + 1 : NULL;
        } while (cursor != NULL);
        if (columns == 0u) {
            reason = "expected index,offset_rad,a1_rad,b1_rad,... header";
            if (n < 4u || n % 2u != 0u || strcmp(values[0], "index") != 0 ||
                strcmp(values[1], "offset_rad") != 0) goto fail;
            p.count = count;
            p.harmonics = (n - 2u) / 2u;
            if (p.harmonics == 0u || p.harmonics > JOINT_FOURIER_MAX_HARMONICS) {
                reason = "harmonic count is outside the supported range";
                goto fail;
            }
            for (size_t k = 0u; k < p.harmonics; k++) {
                char expected[32];
                snprintf(expected, sizeof(expected), "a%zu_rad", k + 1u);
                if (strcmp(values[2u + 2u * k], expected) != 0) goto fail;
                snprintf(expected, sizeof(expected), "b%zu_rad", k + 1u);
                if (strcmp(values[3u + 2u * k], expected) != 0) goto fail;
            }
            reason = "coefficient allocation failed";
            if (count > SIZE_MAX / p.harmonics / sizeof(double)) goto fail;
            p.offset = calloc(count, sizeof(*p.offset));
            p.sine = calloc(count * p.harmonics, sizeof(*p.sine));
            p.cosine = calloc(count * p.harmonics, sizeof(*p.cosine));
            p.configured = calloc(count, sizeof(*p.configured));
            if (!p.offset || !p.sine || !p.cosine || !p.configured) goto fail;
            columns = n;
        } else {
            char *end;
            unsigned long index;
            size_t member = count;

            reason = "invalid row width or decimal index";
            if (n != columns || !isdigit((unsigned char)*values[0])) goto fail;
            errno = 0;
            index = strtoul(values[0], &end, 10);
            if (errno != 0 || *end != '\0' || index > UINT_MAX) goto fail;
            for (size_t i = 0u; i < count; i++) {
                if (indices[i] == index) { member = i; break; }
            }
            reason = "unknown index or duplicate joint row";
            if (member == count || p.configured[member]) goto fail;
            reason = "invalid or nonfinite coefficient";
            if (fourier_csv_number(values[1], &p.offset[member]) != 0) goto fail;
            for (size_t k = 0u; k < p.harmonics; k++) {
                size_t j = member * p.harmonics + k;
                if (fourier_csv_number(values[2u + 2u * k], &p.sine[j]) != 0 ||
                    fourier_csv_number(values[3u + 2u * k], &p.cosine[j]) != 0) goto fail;
            }
            p.configured[member] = 1u;
            rows++;
        }
    }
    reason = "empty CSV or read failure";
    if (ferror(input) || rows == 0u) goto fail;
    fclose(input);
    *out = p;
    if (error != NULL && error_size > 0u) error[0] = '\0';
    return 0;
fail:
    if (error != NULL && error_size > 0u) {
        snprintf(error, error_size, "%s:%zu: %s", path != NULL ? path : "(null)", line_no, reason);
    }
    if (input != NULL) fclose(input);
    joint_fourier_profile_free(&p);
    return -1;
}
