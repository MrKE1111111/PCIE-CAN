#ifndef JOINT_FEEDBACK_CSV_H
#define JOINT_FEEDBACK_CSV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint64_t control_us;
    uint64_t control_cycle;
    uint64_t trajectory_id;
    uint64_t elapsed_us;
    uint64_t loop_dt_us;
    uint64_t overruns;
    uint64_t wake_late_us;
    uint64_t compute_us;
    uint64_t send_us;
    uint64_t completed_cycles;
    const char *mode;
    const char *phase;
    const char *stage;
    bool valid;
    char reason[96];
} joint_feedback_context;

typedef struct {
    unsigned int index;
    unsigned int bus;
    unsigned int id;
    uint64_t feedback_us;
    uint64_t control_dt_us;
    double position;
    double velocity;
    double torque_feedback;
    double start;
    double goal;
    double target;
    double trajectory_velocity;
    double trajectory_acceleration; /* Reference acceleration only. */
    double target_velocity;
    double torque_command;
    double integral;
    double torque_limit;
    double velocity_limit;
    bool feedback_fresh;
    bool control_updated;
    int send_status; /* 1: success, -1: failed, 0: not attempted. */
    double control_velocity; /* Raw velocity above is retained for diagnosis. */
    bool hold_zero_velocity;
    bool hold_integral_frozen;
    double pid_torque;
    double gravity_torque;
    double force_torque;
    double torque_unclamped;
    bool integral_limited; /* Feedforward-aware anti-windup rejected an update. */
} joint_feedback_sample;

typedef struct {
    const char *path;
    size_t frames;
    size_t rows;
    size_t dropped_frames;
} joint_feedback_result;

/* Lifecycle operations belong to the console thread. The worker performs only
 * bounded copies into a preallocated queue, using trylock. No disk IO or actual
 * acceleration calculation runs on the control thread. count is arbitrary.
 * group name and ordered indices select the producer whose frames are logged. */
int joint_feedback_csv_start(const char *directory, const char *group, size_t count,
                              const unsigned int *indices, const char **path);
bool joint_feedback_csv_active(void);
int joint_feedback_csv_record(const char *group, size_t count,
                               const joint_feedback_context *context,
                               const joint_feedback_sample *samples);
int joint_feedback_csv_stop(joint_feedback_result *result);

#endif
