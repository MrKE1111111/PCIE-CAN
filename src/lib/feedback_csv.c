#define _POSIX_C_SOURCE 200809L

#include "feedback_csv.h"

#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <stdio.h>
#include <sys/stat.h>
#include <sys/file.h>
#include <time.h>
#include <unistd.h>

enum {
    FEEDBACK_QUEUE_SIZE = 4096,
    FEEDBACK_BATCH_SIZE = 128,
    FEEDBACK_PATH_SIZE = 512,
};

typedef struct
{
    uint64_t monotonic_us;
    float velocity;
    float torque;
    float position_rad;
} feedback_csv_sample;

static struct
{
    pthread_mutex_t lock;
    pthread_cond_t ready;
    pthread_t writer;
    atomic_bool active;
    FILE *output;
    bool stopping;
    size_t slot;
    size_t head;
    size_t count;
    size_t written;
    size_t dropped;
    uint64_t started_us;
    uint64_t last_us;
    int write_error;
    char path[FEEDBACK_PATH_SIZE];
    feedback_csv_sample queue[FEEDBACK_QUEUE_SIZE];
} recording = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .ready = PTHREAD_COND_INITIALIZER,
};

static void *write_feedback(void *arg)
{
    FILE *output = arg;
    feedback_csv_sample batch[FEEDBACK_BATCH_SIZE];

    for (;;) {
        size_t count;
        size_t i;

        pthread_mutex_lock(&recording.lock);
        while (recording.count == 0u && !recording.stopping) {
            pthread_cond_wait(&recording.ready, &recording.lock);
        }
        count = recording.count < FEEDBACK_BATCH_SIZE ? recording.count : FEEDBACK_BATCH_SIZE;
        for (i = 0u; i < count; i++) {
            batch[i] = recording.queue[recording.head];
            recording.head = (recording.head + 1u) % FEEDBACK_QUEUE_SIZE;
        }
        recording.count -= count;
        pthread_mutex_unlock(&recording.lock);

        if (count == 0u) {
            break;
        }
        for (i = 0u; i < count && recording.write_error == 0; i++) {
            if (fprintf(output, "%" PRIu64 ",%.9g,%.9g,%.9g\n",
                        batch[i].monotonic_us, batch[i].velocity, batch[i].torque,
                        batch[i].position_rad) < 0) {
                recording.write_error = errno != 0 ? errno : EIO;
                break;
            }
            recording.written++;
        }
    }
    if (fclose(output) != 0 && recording.write_error == 0) {
        recording.write_error = errno != 0 ? errno : EIO;
    }
    return NULL;
}

int feedback_csv_start(const char *directory, unsigned int index, size_t slot,
                       const char **path)
{
    struct timespec real_time;
    struct timespec monotonic;
    struct tm date;
    char timestamp[32];
    FILE *output;
    int length;
    int error;

    if (recording.output != NULL) {
        errno = EALREADY;
        return -1;
    }
    if (mkdir(directory, 0777) != 0 && errno != EEXIST) {
        return -1;
    }
    if (clock_gettime(CLOCK_REALTIME, &real_time) != 0 ||
        localtime_r(&real_time.tv_sec, &date) == NULL) {
        return -1;
    }
    if (strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &date) == 0u) {
        errno = EOVERFLOW;
        return -1;
    }
    length = snprintf(recording.path, sizeof(recording.path), "%s/motor%02u_%s_%09ld.csv",
                      directory, index, timestamp, real_time.tv_nsec);
    if (length < 0 || (size_t)length >= sizeof(recording.path)) {
        errno = ENAMETOOLONG;
        return -1;
    }
    output = fopen(recording.path, "wx");
    if (output == NULL) {
        return -1;
    }
    if (flock(fileno(output), LOCK_EX | LOCK_NB) != 0) {
        int saved_error = errno;
        fclose(output);
        unlink(recording.path);
        errno = saved_error;
        return -1;
    }
    if (fputs(FEEDBACK_CSV_HEADER "\n", output) == EOF ||
        fflush(output) != 0 || clock_gettime(CLOCK_MONOTONIC, &monotonic) != 0) {
        error = errno != 0 ? errno : EIO;
    } else {
        pthread_mutex_lock(&recording.lock);
        recording.slot = slot;
        recording.head = 0u;
        recording.count = 0u;
        recording.written = 0u;
        recording.dropped = 0u;
        recording.write_error = 0;
        recording.started_us = (uint64_t)monotonic.tv_sec * 1000000ULL +
                               (uint64_t)monotonic.tv_nsec / 1000ULL;
        recording.last_us = recording.started_us;
        recording.stopping = false;
        error = pthread_create(&recording.writer, NULL, write_feedback, output);
        if (error == 0) {
            recording.output = output;
            atomic_store_explicit(&recording.active, true, memory_order_release);
        }
        pthread_mutex_unlock(&recording.lock);
    }
    if (error != 0) {
        fclose(output);
        unlink(recording.path);
        errno = error;
        return -1;
    }
    *path = recording.path;
    return 0;
}

bool feedback_csv_active(void)
{
    return atomic_load_explicit(&recording.active, memory_order_acquire);
}

void feedback_csv_record(size_t slot, uint64_t monotonic_us, float velocity, float torque,
                         float position_rad)
{
    if (!feedback_csv_active()) return;
    pthread_mutex_lock(&recording.lock);
    if (!recording.stopping && recording.output != NULL &&
        slot == recording.slot && monotonic_us >= recording.started_us) {
        if (recording.count == FEEDBACK_QUEUE_SIZE || monotonic_us < recording.last_us ||
            !isfinite(velocity) || !isfinite(torque) || !isfinite(position_rad)) {
            recording.dropped++;
        } else {
            size_t tail = (recording.head + recording.count) % FEEDBACK_QUEUE_SIZE;

            recording.queue[tail] = (feedback_csv_sample){monotonic_us, velocity, torque, position_rad};
            recording.count++;
            recording.last_us = monotonic_us;
            pthread_cond_signal(&recording.ready);
        }
    }
    pthread_mutex_unlock(&recording.lock);
}

int feedback_csv_stop(feedback_csv_result *result)
{
    int error;

    pthread_mutex_lock(&recording.lock);
    if (recording.output == NULL) {
        pthread_mutex_unlock(&recording.lock);
        return 0;
    }
    result->path = recording.path;
    atomic_store_explicit(&recording.active, false, memory_order_release);
    recording.stopping = true;
    pthread_cond_signal(&recording.ready);
    pthread_mutex_unlock(&recording.lock);

    error = pthread_join(recording.writer, NULL);
    if (error != 0) {
        errno = error;
        return -1;
    }

    pthread_mutex_lock(&recording.lock);
    recording.output = NULL;
    result->written = recording.written;
    result->dropped = recording.dropped;
    error = recording.write_error;
    pthread_mutex_unlock(&recording.lock);

    if (error != 0) {
        errno = error;
        return -1;
    }
    return 1;
}
