#define _POSIX_C_SOURCE 200809L
#include "joint_feedback_csv.h"

#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/file.h>
#include <time.h>
#include <unistd.h>

enum { JOINT_FEEDBACK_QUEUE_FRAMES = 1024, JOINT_FEEDBACK_PATH_SIZE = 512 };

static struct {
    pthread_mutex_t lock;
    pthread_cond_t ready;
    pthread_t writer;
    atomic_bool active;
    atomic_size_t dropped;
    bool stopping;
    FILE *output;
    char path[JOINT_FEEDBACK_PATH_SIZE];
    char group[128];
    size_t count;
    unsigned int *indices;
    joint_feedback_context *contexts;
    joint_feedback_sample *queue;
    joint_feedback_sample *batch;
    size_t head;
    size_t used;
    size_t frames;
    size_t rows;
    int error;
} recording = { .lock = PTHREAD_MUTEX_INITIALIZER, .ready = PTHREAD_COND_INITIALIZER };

static int write_frame(const joint_feedback_context *context, const joint_feedback_sample *samples)
{
    size_t dropped = atomic_load_explicit(&recording.dropped, memory_order_relaxed);
    for (size_t i = 0; i < recording.count; i++) {
        const joint_feedback_sample *sample = &samples[i];
        uint64_t age_us = sample->feedback_us <= context->control_us ?
                           context->control_us - sample->feedback_us : 0;
        bool torque_saturated = fabs(sample->torque_command) >= sample->torque_limit - 1e-6;
        bool velocity_saturated = fabs(sample->target_velocity) >= sample->velocity_limit - 1e-6;
        int result = fprintf(recording.output,
            "%" PRIu64 ",%u,%u,%u,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ","
            "%s,%s,%s,%" PRIu64 ",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
            "%u,%u,%u,%u,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%d,%u,%s,%zu,"
            "%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%.9g,%u,%u,%.9g,%.9g,%.9g,%.9g,%u\n",
            sample->feedback_us, sample->index, sample->bus, sample->id,
            context->control_us, context->control_cycle, context->trajectory_id, context->elapsed_us,
            context->mode, context->phase, context->stage, context->completed_cycles,
            sample->position, sample->velocity, sample->torque_feedback, sample->start, sample->goal,
            sample->target, sample->trajectory_velocity, sample->trajectory_acceleration,
            sample->target_velocity, sample->torque_command, sample->integral,
            sample->torque_limit, sample->velocity_limit,
            torque_saturated, velocity_saturated, sample->feedback_fresh, sample->control_updated,
            age_us, sample->control_dt_us, context->loop_dt_us, context->overruns,
            sample->send_status, context->valid, context->reason, dropped,
            context->wake_late_us, context->compute_us, context->send_us,
            sample->control_velocity, sample->hold_zero_velocity,
            sample->hold_integral_frozen, sample->pid_torque, sample->gravity_torque,
            sample->force_torque, sample->torque_unclamped, sample->integral_limited);
        if (result < 0) return -1;
        recording.rows++;
    }
    recording.frames++;
    return 0;
}

static void *write_feedback(void *unused)
{
    (void)unused;
    for (;;) {
        joint_feedback_context context;
        pthread_mutex_lock(&recording.lock);
        while (recording.used == 0 && !recording.stopping) {
            pthread_cond_wait(&recording.ready, &recording.lock);
        }
        if (recording.used == 0) {
            pthread_mutex_unlock(&recording.lock);
            break;
        }
        context = recording.contexts[recording.head];
        memcpy(recording.batch, recording.queue + recording.head * recording.count,
               recording.count * sizeof(*recording.batch));
        recording.head = (recording.head + 1) % JOINT_FEEDBACK_QUEUE_FRAMES;
        recording.used--;
        pthread_mutex_unlock(&recording.lock);
        if (!recording.error && write_frame(&context, recording.batch) != 0) {
            recording.error = errno ? errno : EIO;
        }
    }
    if (fclose(recording.output) != 0 && !recording.error) recording.error = errno ? errno : EIO;
    return NULL;
}

bool joint_feedback_csv_active(void)
{
    return atomic_load_explicit(&recording.active, memory_order_acquire);
}

int joint_feedback_csv_start(const char *directory, const char *group, size_t count,
                              const unsigned int *indices, const char **path)
{
    struct timespec now;
    struct tm date;
    char timestamp[32];
    int error;
    if (recording.output != NULL) { errno = EALREADY; return -1; }
    if (!directory || !group || !*group || strlen(group) >= sizeof(recording.group) ||
        !count || !indices || !path ||
        count > SIZE_MAX / JOINT_FEEDBACK_QUEUE_FRAMES / sizeof(*recording.queue)) {
        errno = EINVAL;
        return -1;
    }
    for (const char *c = group; *c; c++) {
        if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') ||
              (*c >= '0' && *c <= '9') || *c == '_' || *c == '-')) {
            errno = EINVAL;
            return -1;
        }
    }
    if (mkdir(directory, 0777) != 0 && errno != EEXIST) return -1;
    if (clock_gettime(CLOCK_REALTIME, &now) != 0 || !localtime_r(&now.tv_sec, &date) ||
        !strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &date)) return -1;
    int length = snprintf(recording.path, sizeof(recording.path), "%s/group_%s_%s_%09ld.csv",
                          directory, group, timestamp, now.tv_nsec);
    if (length < 0 || (size_t)length >= sizeof(recording.path)) { errno = ENAMETOOLONG; return -1; }
    recording.indices = calloc(count, sizeof(*recording.indices));
    recording.contexts = calloc(JOINT_FEEDBACK_QUEUE_FRAMES, sizeof(*recording.contexts));
    recording.queue = calloc(count * JOINT_FEEDBACK_QUEUE_FRAMES, sizeof(*recording.queue));
    recording.batch = calloc(count, sizeof(*recording.batch));
    if (!recording.indices || !recording.contexts || !recording.queue || !recording.batch) {
        error = ENOMEM;
        goto fail;
    }
    recording.output = fopen(recording.path, "wx");
    if (!recording.output) { error = errno; goto fail; }
    if (flock(fileno(recording.output), LOCK_EX | LOCK_NB) != 0) { error = errno; goto fail; }
    if (fputs("monotonic_us,index,bus,id,control_us,control_cycle,trajectory_id,elapsed_us,"
              "mode,phase,stage,completed_cycles,position_rad,velocity_rad_s,torque_nm,"
              "qA_rad,qB_rad,target_rad,trajectory_vel_rad_s,trajectory_acc_rad_s2,"
              "target_vel_rad_s,torque_cmd_nm,integral_nm,torque_limit_nm,velocity_limit_rad_s,"
              "torque_saturated,velocity_saturated,feedback_fresh,control_updated,feedback_age_us,"
              "control_dt_us,loop_dt_us,overruns,send_status,valid,reason,logger_dropped_frames,"
              "wake_late_us,compute_us,send_us,control_velocity_rad_s,hold_zero_velocity,"
              "hold_integral_frozen,pid_torque_nm,gravity_torque_nm,force_torque_nm,"
              "torque_unclamped_nm,integral_limited\n",
              recording.output) == EOF || fflush(recording.output) != 0) {
        error = errno ? errno : EIO;
        goto fail;
    }
    memcpy(recording.indices, indices, count * sizeof(*indices));
    strcpy(recording.group, group);
    recording.count = count;
    recording.head = recording.used = recording.frames = recording.rows = 0;
    recording.error = 0;
    recording.stopping = false;
    atomic_store(&recording.dropped, 0);
    error = pthread_create(&recording.writer, NULL, write_feedback, NULL);
    if (error) goto fail;
    atomic_store_explicit(&recording.active, true, memory_order_release);
    *path = recording.path;
    return 0;
fail:
    if (recording.output) { fclose(recording.output); unlink(recording.path); }
    recording.output = NULL;
    free(recording.indices); free(recording.contexts); free(recording.queue); free(recording.batch);
    recording.indices = NULL; recording.contexts = NULL; recording.queue = recording.batch = NULL;
    errno = error;
    return -1;
}

int joint_feedback_csv_record(const char *group, size_t count,
                               const joint_feedback_context *context,
                               const joint_feedback_sample *samples)
{
    if (!joint_feedback_csv_active()) return 0;
    if (pthread_mutex_trylock(&recording.lock) != 0) {
        atomic_fetch_add_explicit(&recording.dropped, 1, memory_order_relaxed);
        return 0;
    }
    if (!joint_feedback_csv_active() || count != recording.count || strcmp(group, recording.group)) {
        pthread_mutex_unlock(&recording.lock);
        return 0;
    }
    for (size_t i = 0; i < count; i++) {
        if (samples[i].index != recording.indices[i]) {
            pthread_mutex_unlock(&recording.lock);
            return 0;
        }
    }
    if (recording.used == JOINT_FEEDBACK_QUEUE_FRAMES) {
        atomic_fetch_add_explicit(&recording.dropped, 1, memory_order_relaxed);
        pthread_mutex_unlock(&recording.lock);
        return 0;
    }
    size_t tail = (recording.head + recording.used) % JOINT_FEEDBACK_QUEUE_FRAMES;
    recording.contexts[tail] = *context;
    memcpy(recording.queue + tail * count, samples, count * sizeof(*samples));
    recording.used++;
    pthread_cond_signal(&recording.ready);
    pthread_mutex_unlock(&recording.lock);
    return 1;
}

int joint_feedback_csv_stop(joint_feedback_result *result)
{
    pthread_mutex_lock(&recording.lock);
    if (!recording.output) { pthread_mutex_unlock(&recording.lock); return 0; }
    atomic_store_explicit(&recording.active, false, memory_order_release);
    recording.stopping = true;
    pthread_cond_signal(&recording.ready);
    pthread_mutex_unlock(&recording.lock);
    int error = pthread_join(recording.writer, NULL);
    if (error) { errno = error; return -1; }
    result->path = recording.path;
    result->frames = recording.frames;
    result->rows = recording.rows;
    result->dropped_frames = atomic_load(&recording.dropped);
    error = recording.error;
    recording.output = NULL;
    free(recording.indices); free(recording.contexts); free(recording.queue); free(recording.batch);
    recording.indices = NULL; recording.contexts = NULL; recording.queue = recording.batch = NULL;
    if (error) { errno = error; return -1; }
    return 1;
}
