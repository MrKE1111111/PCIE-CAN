#include "feedback_csv_reader.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(value) do { if (!(value)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #value); exit(1); } } while (0)

int main(void)
{
    const char *headers[] = {
        "monotonic_us,velocity_rad_s,torque_nm",
        "monotonic_us,velocity_rad_s,torque_nm,position_rad",
        "monotonic_us,velocity_rad_s,acceleration_rad_s2,torque_nm",
        "monotonic_us,velocity_rad_s,acceleration_rad_s2,torque_nm,position_rad"
    };
    const char *rows[] = {"1000,0.2,0.5", "1000,0.2,0.5,1.2", "1000,0.2,,0.5", "1000,0.2,0.9,0.5,1.2"};
    for (size_t i = 0; i < 4; i++) {
        FILE *file = tmpfile();
        CHECK(file != NULL);
        fprintf(file, "%s\n%s\n", headers[i], rows[i]);
        rewind(file);
        feedback_csv_reader reader = {.input=file, .path="fixture"};
        feedback_sample sample;
        CHECK(feedback_csv_read_sample(&reader, &sample) == 1);
        CHECK(sample.time_us == 1000 && fabs(sample.velocity_rad_s-0.2) < 1e-12 && fabs(sample.torque_nm-0.5) < 1e-12);
        CHECK(sample.has_position == (i == 1 || i == 3));
        if (sample.has_position) CHECK(fabs(sample.position_rad-1.2) < 1e-12);
        CHECK(feedback_csv_read_sample(&reader, &sample) == 0);
        fclose(file);
    }
    puts("feedback reader: legacy and acceleration-enriched formats passed");
    return 0;
}
