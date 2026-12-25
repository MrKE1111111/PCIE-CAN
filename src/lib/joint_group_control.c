/* Generic joint-group execution. Included by main.c after control.c.
 * Position trajectories use console_control_torque(); scale force bypasses it.
 */
#include "joint_trajectory.h"
#include "joint_cycle.h"
#include "joint_fourier.h"
#include "joint_fourier_csv.h"
#include "joint_feedback_csv.h"
#include "joint_hold.h"
#include <stdarg.h>
#include "arm_dynamics.h"

#ifndef ELF3_URDF
#define ELF3_URDF "models/elf3.urdf"
#endif

#define ELF3_MODEL_JOINT_COUNT 29u
#define SCALE_DEFAULT_LIFT_MM 30.0
#define SCALE_CONTACT_DURATION_MS 1000u
#define SCALE_MAX_FORCE_N 100.0
#define SCALE_RAMP_US 500000u
#define SCALE_UNLOAD_US 250000u
#define SCALE_MAX_SINK_M 0.010
#define SCALE_MAX_RISE_M 0.015
#define SCALE_MAX_SPEED_RAD_S 0.5

/* Initial viscous damping in N m s/rad, indices 15..21. Independent of
 * position/velocity controller gains. No position spring in force mode. */
static const double scale_damping[ARM_DYNAMICS_CONTROLLED_JOINTS] = {
    2.5, 2.0, 2.0, 2.5, 1.0, 1.0, 1.0
};

static const char *const elf3_model_pinocchio_joints[ELF3_MODEL_JOINT_COUNT] = {
    "waist_y_joint", "waist_x_joint", "waist_z_joint",
    "l_hip_y_joint", "l_hip_x_joint", "l_hip_z_joint",
    "l_knee_y_joint", "l_ankle_y_joint", "l_ankle_x_joint",
    "r_hip_y_joint", "r_hip_x_joint", "r_hip_z_joint",
    "r_knee_y_joint", "r_ankle_y_joint", "r_ankle_x_joint",
    "l_shoulder_y_joint", "l_shoulder_x_joint", "l_shoulder_z_joint",
    "l_elbow_y_joint", "l_wrist_x_joint", "l_wrist_y_joint",
    "l_wrist_z_joint",
    "r_shoulder_y_joint", "r_shoulder_x_joint", "r_shoulder_z_joint",
    "r_elbow_y_joint", "r_wrist_x_joint", "r_wrist_y_joint",
    "r_wrist_z_joint",
};

static const char *const elf3_left_arm_pinocchio_joints[7] = {
    "l_shoulder_y_joint", "l_shoulder_x_joint", "l_shoulder_z_joint",
    "l_elbow_y_joint", "l_wrist_x_joint", "l_wrist_y_joint",
    "l_wrist_z_joint",
};

typedef struct
{
    unsigned int index;
    double first;
    double second;
} console_joint_cycle_request;

typedef struct
{
    const char *path;
    unsigned int period_ms;
    unsigned int repetitions;
} console_joint_fourier_request;

typedef enum
{
    JOINT_GROUP_ACQUIRING,
    JOINT_GROUP_MOVING,
    JOINT_GROUP_HOLDING,
    JOINT_GROUP_STOPPED,
    JOINT_GROUP_FAILED,
} joint_group_phase;

typedef enum
{
    SCALE_PHASE_NONE,
    SCALE_PHASE_APPROACH,
    SCALE_PHASE_CONTACT,
    SCALE_PHASE_FORCE,
    SCALE_PHASE_UNLOAD,
    SCALE_PHASE_GUARD,
    SCALE_PHASE_BRAKE,
    SCALE_PHASE_RETRACT,
} scale_phase;

typedef enum
{
    SCALE_SUBMIT_NONE,
    SCALE_SUBMIT_APPROACH,
} scale_submit_kind;

typedef struct
{
    bool valid;
    double q_contact[ELF3_MODEL_JOINT_COUNT];
    double q_approach[ARM_DYNAMICS_CONTROLLED_JOINTS];
    double tcp_position[3];
    double tcp_rotation[9];
    double lift_m;
} scale_teach_state;

static scale_teach_state g_scale_teach;
static scale_submit_kind g_scale_submit = SCALE_SUBMIT_NONE;

typedef struct
{
    motor_map_entry motor;
    size_t slot;
    bxi_motor_limits wire_limits;
    joint_motion_limit motion_limit;
    console_control_config control;
    double tracking_error_max;
    bool aux_enabled;
    uint64_t disable_sent_us;
    unsigned int disable_replies;
    bxi_motor_reply reply;
    uint64_t feedback_us;
    uint64_t integrated_us;
    uint64_t logged_feedback_us;
    double integral;
    joint_hold_filter hold_filter;
    double control_velocity;
    double pid_torque;
    double gravity_torque;
    double force_torque;
    double torque_unclamped;
    bool integral_limited;
    double target_velocity;
    float torque;
    double error_squared_sum;
    double error_max;
    size_t samples;
} joint_group_member;

typedef struct
{
    bxi_motor_reply reply;
    double start_position;
    double goal_position;
    double target;
    double trajectory_velocity;
    double trajectory_acceleration;
    double target_velocity;
    double torque;
    double control_velocity;
    bool hold_zero_velocity;
    bool hold_integral_frozen;
    double rms_error;
    double max_error;
    uint64_t feedback_us;
} joint_group_status;

typedef struct joint_group_control
{
    flash_state *state;
    pthread_t thread;
    pthread_mutex_t lock;
    pthread_cond_t startup_cond;
    bool startup_done;
    int startup_result;
    char startup_error[192];
    console_rt_config rt_config;
    console_rt_thread_status rt_status;
    console_rt_timing timing;
    console_rt_timing timing_max;
    bool active;
    bool joined;
    bool stop;
    bool pending;
    bool relative;
    bool request_cycling;
    size_t request_cycle_member;
    double request_cycle_first;
    double request_cycle_second;
    bool cycling;
    bool request_fourier;
    bool fourier_active;
    double request_period_s;
    uint64_t request_repetitions;
    joint_fourier_profile request_profile;
    joint_fourier_profile active_profile;
    joint_fourier fourier;
    joint_fourier_sample_info fourier_info;
    bool canfd;
    bool previous_can_output;
    bool previous_motor_input;
    joint_group_phase phase;
    char reason[96];
    char name[MOTOR_NAME_LEN];
    size_t count;
    unsigned int requested_duration_ms;
    uint64_t cycles;
    uint64_t overruns;
    joint_group_member *members;
    joint_group_status *status;
    joint_feedback_sample *telemetry;
    uint64_t trajectory_id;
    joint_motion_limit *limits;
    double *storage;
    double *request;
    double *start;
    double *target;
    double *position;
    double *velocity;
    double *acceleration;
    double *candidate_start;
    double *candidate_target;
    joint_trajectory trajectory;
    joint_cycle cycle;
    joint_cycle_sample_info cycle_info;
    arm_dynamics_t *dynamics;
    bool pinocchio_gravity;
    size_t model_q_count;
    bool scale_enabled;
    scale_phase scale_phase;
    bool scale_force_pending;
    bool scale_stop_requested;
    double scale_force_n;
    double scale_command_n;
    double scale_release_n;
    uint64_t scale_ramp_us;
    double scale_contact_z_m;
    double scale_contact[ARM_DYNAMICS_CONTROLLED_JOINTS];
    double scale_approach[ARM_DYNAMICS_CONTROLLED_JOINTS];
} joint_group_control;

static void console_joint_reason(joint_group_control *group, const char *format, ...)
{
    va_list arguments;

    va_start(arguments, format);
    pthread_mutex_lock(&group->lock);
    vsnprintf(group->reason, sizeof(group->reason), format, arguments);
    pthread_mutex_unlock(&group->lock);
    va_end(arguments);
}

static const char *console_joint_phase_name(joint_group_phase phase)
{
    switch (phase) {
    case JOINT_GROUP_ACQUIRING: return "acquiring";
    case JOINT_GROUP_MOVING: return "moving";
    case JOINT_GROUP_HOLDING: return "holding";
    case JOINT_GROUP_STOPPED: return "stopped";
    case JOINT_GROUP_FAILED: return "failed";
    }
    return "unknown";
}

static bool console_joint_active(const flash_state *state)
{
    joint_group_control *group = state->joint_group;
    bool active = false;

    if (group != NULL) {
        pthread_mutex_lock(&group->lock);
        active = group->active;
        pthread_mutex_unlock(&group->lock);
    }
    return active;
}

static void console_joint_free(joint_group_control *group)
{
    if (group != NULL) {
        arm_dynamics_destroy(group->dynamics);
        free(group->members);
        free(group->status);
        free(group->telemetry);
        free(group->limits);
        free(group->storage);
        joint_fourier_profile_free(&group->request_profile);
        joint_fourier_profile_free(&group->active_profile);
        pthread_cond_destroy(&group->startup_cond);
        pthread_mutex_destroy(&group->lock);
        free(group);
    }
}

static int console_joint_number(const char *text, double *value)
{
    char *end;

    errno = 0;
    *value = strtod(text, &end);
    return errno == 0 && end != text && *trim_space(end) == '\0' && isfinite(*value) ? 0 : -1;
}

static const char *console_scale_urdf_path(void)
{
    const char *path = getenv("BXI_PINOCCHIO_URDF");
    return path != NULL && path[0] != '\0' ? path : ELF3_URDF;
}

static const char *console_scale_phase_name(scale_phase phase)
{
    switch (phase) {
    case SCALE_PHASE_APPROACH: return "approach";
    case SCALE_PHASE_CONTACT: return "contact";
    case SCALE_PHASE_FORCE: return "force";
    case SCALE_PHASE_UNLOAD: return "unload";
    case SCALE_PHASE_GUARD: return "guard_hold";
    case SCALE_PHASE_BRAKE: return "brake";
    case SCALE_PHASE_RETRACT: return "retract";
    default: return "none";
    }
}

/* This loader knows motor indices, but has no left/right-arm special cases. */
static joint_group_control *console_joint_load_group(flash_state *state,
                                                     const char *path, const char *name)
{
    joint_group_control *group;
    FILE *input;
    char line[LINE_LEN];
    size_t line_no = 0u;

    if (name == NULL || name[0] == '\0' || strlen(name) >= MOTOR_NAME_LEN ||
        state->config.entry_count == 0u) {
        return NULL;
    }
    input = fopen(path, "r");
    if (input == NULL) {
        fprintf(stderr, "joint_move: %s: %s\n", path, strerror(errno));
        return NULL;
    }
    group = calloc(1u, sizeof(*group));
    if (group == NULL) {
        fclose(input);
        return NULL;
    }
    if (console_rt_mutex_init(&group->lock) != 0) {
        fclose(input);
        free(group);
        return NULL;
    }
    if (pthread_cond_init(&group->startup_cond, NULL) != 0) {
        pthread_mutex_destroy(&group->lock);
        fclose(input);
        free(group);
        return NULL;
    }
    group->members = calloc(state->config.entry_count, sizeof(*group->members));
    if (group->members == NULL) {
        goto fail;
    }
    group->state = state;
    group->canfd = state->debug_use_canfd;
    snprintf(group->name, sizeof(group->name), "%s", name);
    while (fgets(line, sizeof(line), input) != NULL) {
        char *column[7];
        char *cursor;
        char *comment;
        unsigned int index;
        double values[5];
        const motor_map_entry *motor;
        joint_group_member *joint;
        size_t slot;

        line_no++;
        if (strchr(line, '\n') == NULL && !feof(input)) {
            goto bad_line;
        }
        comment = strchr(line, '#');
        if (comment != NULL) {
            *comment = '\0';
        }
        cursor = trim_space(line);
        if (*cursor == '\0') {
            continue;
        }
        for (size_t i = 0u; i < 7u; i++) {
            column[i] = strsep(&cursor, ",");
            if (column[i] == NULL) {
                goto bad_line;
            }
            column[i] = trim_space(column[i]);
        }
        if (cursor != NULL) {
            goto bad_line;
        }
        if (strcmp(column[0], "group") == 0 && strcmp(column[1], "index") == 0) {
            continue;
        }
        if (strcmp(column[0], name) != 0) {
            continue;
        }
        if (group->count >= state->config.entry_count ||
            parse_uint_arg(column[1], &index) != 0) {
            goto bad_line;
        }
        for (size_t i = 0u; i < 5u; i++) {
            if (console_joint_number(column[i + 2u], &values[i]) != 0) {
                goto bad_line;
            }
        }
        motor = console_motor_by_index(state, index, &slot);
        if (motor == NULL) {
            goto bad_line;
        }
        for (size_t i = 0u; i < group->count; i++) {
            if (group->members[i].slot == slot) {
                goto bad_line;
            }
        }
        joint = &group->members[group->count];
        joint->motor = *motor;
        joint->slot = slot;
        joint->wire_limits = *limits_for_entry(state, motor);
        joint->control.position_mode = true;
        joint->motion_limit = (joint_motion_limit){values[0], values[1], values[2], values[3]};
        joint->tracking_error_max = values[4];
        if (console_load_closed_loop_defaults(state, motor, &joint->control) != 0 ||
            values[0] >= values[1] || values[2] <= 0.0 || values[3] <= 0.0 || values[4] <= 0.0 ||
            values[0] < joint->wire_limits.p_min || values[1] > joint->wire_limits.p_max ||
            joint->wire_limits.p_min > 0.0f || joint->wire_limits.p_max < 0.0f ||
            joint->wire_limits.kp_min != 0.0f || joint->wire_limits.kd_min != 0.0f ||
            values[2] > joint->control.max_velocity || values[2] > joint->wire_limits.v_max ||
            values[2] > -joint->wire_limits.v_min || joint->control.max_torque <= 0.0f ||
            joint->control.max_torque > fminf(-joint->wire_limits.t_min, joint->wire_limits.t_max)) {
            goto bad_line;
        }
        joint->control.max_velocity = (float)values[2];
        group->count++;
    }
    if (ferror(input) || group->count == 0u) {
        fprintf(stderr, "joint_move: group '%s' missing/empty or unreadable: %s\n", name, path);
        goto fail;
    }
    group->status = calloc(group->count, sizeof(*group->status));
    group->telemetry = calloc(group->count, sizeof(*group->telemetry));
    group->limits = calloc(group->count, sizeof(*group->limits));
    group->storage = calloc(group->count * 8u, sizeof(*group->storage));
    if (group->status == NULL || group->telemetry == NULL || group->limits == NULL || group->storage == NULL) {
        goto fail;
    }
    group->request = group->storage;
    group->start = group->request + group->count;
    group->target = group->start + group->count;
    group->position = group->target + group->count;
    group->velocity = group->position + group->count;
    group->acceleration = group->velocity + group->count;
    group->candidate_start = group->acceleration + group->count;
    group->candidate_target = group->candidate_start + group->count;
    for (size_t i = 0u; i < group->count; i++) {
        group->limits[i] = group->members[i].motion_limit;
    }
    {
        const char *enable = getenv("BXI_PINOCCHIO_GRAVITY");
        if (enable != NULL &&
            (strcmp(enable, "1") == 0 || strcmp(enable, "true") == 0 ||
             strcmp(enable, "on") == 0)) {
            const char *urdf_path = getenv("BXI_PINOCCHIO_URDF");
            char dynamics_error[256] = {0};
            if (strcmp(name, "left_arm") != 0 || group->count != 7u) {
                fprintf(stderr,
                        "joint_move: Pinocchio gravity currently supports only 7-joint left_arm\n");
                goto fail;
            }
            if (urdf_path == NULL || urdf_path[0] == '\0') urdf_path = ELF3_URDF;
            if (arm_dynamics_create(&group->dynamics, urdf_path,
                                    elf3_model_pinocchio_joints,
                                    ELF3_MODEL_JOINT_COUNT,
                                    elf3_left_arm_pinocchio_joints,
                                    dynamics_error, sizeof(dynamics_error)) != 0) {
                fprintf(stderr, "joint_move: Pinocchio model: %s\n", dynamics_error);
                goto fail;
            }
            group->model_q_count = arm_dynamics_position_count(group->dynamics);
            if (group->model_q_count != ELF3_MODEL_JOINT_COUNT) {
                fprintf(stderr, "joint_move: Pinocchio model has %zu positions, expected %u\n",
                        group->model_q_count, ELF3_MODEL_JOINT_COUNT);
                goto fail;
            }
            group->pinocchio_gravity = true;
            fprintf(stderr, "joint_move: Pinocchio ELF3 full-model gravity feedforward enabled, URDF=%s\n",
                    urdf_path);
        }
    }
    fclose(input);
    return group;

bad_line:
    fprintf(stderr, "joint_move: invalid group configuration: %s:%zu\n", path, line_no);
fail:
    fclose(input);
    console_joint_free(group);
    return NULL;
}

/* Send directly to an explicit member: do not change the existing console's
 * selected bus/id/limits, and do not call its single-motor execution loop. */
static int console_joint_send(joint_group_control *group, size_t i, bool disable)
{
    joint_group_member *joint = &group->members[i];
    canfd_packet packet;
    int ret;

    memset(&packet, 0, sizeof(packet));
    packet.bus = joint->motor.bus;
    packet.frame.can_id = joint->motor.id;
    packet.frame.len = BXI_MOTOR_MIT_LEN;
    packet.frame.flags = group->canfd ? CANFD_BRS | CANFD_FDF : 0u;
    if (disable) {
        bxi_motor_pack_special(packet.frame.data, BXI_MOTOR_CMD_DISABLE);
    } else {
        bxi_motor_pack_mit(packet.frame.data, &joint->wire_limits,
                           0.0f, 0.0f, 0.0f, 0.0f, joint->torque);
    }
    ret = canfd_send_packet(&packet, 1u);
    group->state->can_stats[packet.bus].tx_packets++;
    if (ret < 0) {
        group->state->can_stats[packet.bus].tx_failed++;
    }
    return ret < 0 ? -1 : 0;
}

/* Consume the ring once for the entire group. Filtering it separately for
 * each motor would discard the other motors' replies. */
static int console_joint_collect_frames(joint_group_control *group, uint64_t first_us,
                                        const uint64_t *teach_sent_us)
{
    rx_can_frame frame;

    for (size_t n = 0u; n < FRAME_RING_SIZE &&
         frame_ring_pop(&group->state->frames, &frame, 0u); n++) {
        for (size_t i = 0u; i < group->count; i++) {
            joint_group_member *joint = &group->members[i];
            bxi_motor_reply reply;
            int ret;

            if (frame.bus != joint->motor.bus || frame.monotonic_us < first_us ||
                (teach_sent_us && frame.monotonic_us < teach_sent_us[i]) ||
                frame.monotonic_us <= joint->feedback_us ||
                !mit_reply_frame_matches(&frame, joint->motor.id)) {
                continue;
            }
            ret = joint->aux_enabled ?
                bxi_motor_unpack_reply(frame.data, frame.len, &joint->wire_limits, &reply) :
                bxi_motor_unpack_reply_legacy_ntc(frame.data, frame.len, &joint->wire_limits, &reply);
            const bool has_enable = ret == 0 && reply.aux_valid &&
                                    reply.aux_payload_valid && reply.aux_id == 0x7u;
            const bool expect_enabled = teach_sent_us == NULL;
            if (ret != 0 || !isfinite(reply.position) || !isfinite(reply.velocity) ||
                !isfinite(reply.torque) ||
                (has_enable && ((reply.aux_payload & (1u << 4)) != 0u) != expect_enabled)) {
                console_joint_reason(group, teach_sent_us ? "invalid_or_enabled_feedback index=%02u" :
                                     "invalid_or_disabled_feedback index=%02u",
                         joint->motor.index);
                return -1;
            }
            joint->reply = reply;
            joint->feedback_us = frame.monotonic_us;
            break;
        }
    }
    return 0;
}

static int console_joint_collect(joint_group_control *group, uint64_t first_us)
{
    return console_joint_collect_frames(group, first_us, NULL);
}

static bool console_joint_fresh(const joint_group_control *group, uint64_t now)
{
    for (size_t i = 0u; i < group->count; i++) {
        uint64_t stamp = group->members[i].feedback_us;

        if (stamp == 0u || stamp > now || now - stamp >= CONSOLE_CONTROL_FEEDBACK_TIMEOUT_US) {
            return false;
        }
    }
    return true;
}

/* A refused descent must leave the previous hold disarmed. Lock held. */
static void console_joint_reject_request(joint_group_control *group)
{
    group->pending = false;
    group->scale_force_pending = false;
    group->scale_force_n = 0.0;
    group->scale_stop_requested = false;
    joint_fourier_profile_free(&group->request_profile);
}

/* q_A is captured from fresh group feedback, not from old references. */
static int console_joint_prepare_trajectory(joint_group_control *group)
{
    size_t bad_joint;
    joint_trajectory candidate;
    joint_cycle candidate_cycle;
    joint_fourier candidate_fourier;
    int ret;

    pthread_mutex_lock(&group->lock);
    if (!group->pending) {
        pthread_mutex_unlock(&group->lock);
        return 0;
    }
    if (group->scale_force_pending && group->scale_stop_requested) {
        console_joint_reject_request(group);
        pthread_mutex_unlock(&group->lock);
        return 1; /* Cancel before the first descent sample. */
    }
    for (size_t i = 0u; i < group->count; i++) {
        if (fabs(group->members[i].reply.velocity) > 0.1) {
            console_joint_reject_request(group);
            pthread_mutex_unlock(&group->lock);
            fprintf(stderr, "joint_move: rejected; index=%02u is not stationary\n",
                    group->members[i].motor.index);
            return 1;
        }
        group->candidate_start[i] = group->members[i].reply.position;
    }
    if (group->request_fourier) {
        joint_fourier_profile *p = &group->request_profile;
        for (size_t i = 0u; i < group->count; i++) {
            if (!p->configured[i]) p->offset[i] = group->candidate_start[i];
            group->candidate_target[i] = p->offset[i];
            for (size_t k = 0u; k < p->harmonics; k++) {
                group->candidate_target[i] += p->cosine[i * p->harmonics + k];
            }
        }
        ret = joint_fourier_init(&candidate_fourier, group->count, p->harmonics,
                                  group->candidate_start, p->offset, p->sine, p->cosine,
                                  group->request_period_s, group->requested_duration_ms / 1000.0,
                                  group->request_repetitions, group->limits, &bad_joint);
    } else if (group->request_cycling) {
        memcpy(group->candidate_target, group->candidate_start,
               group->count * sizeof(*group->candidate_target));
        group->candidate_target[group->request_cycle_member] = group->request_cycle_first;
        ret = joint_cycle_init(&candidate_cycle, group->count, group->request_cycle_member,
                                group->candidate_start, group->request_cycle_first,
                                group->request_cycle_second, group->requested_duration_ms / 1000.0,
                                group->limits, &bad_joint);
    } else if (group->relative) {
        ret = joint_target_from_delta(group->count, group->candidate_start, group->request,
                                       group->candidate_target);
        bad_joint = group->count;
    } else {
        memcpy(group->candidate_target, group->request, group->count * sizeof(*group->target));
        ret = 0;
    }
    if (ret == 0 && !group->request_fourier) {
        ret = joint_trajectory_init(&candidate, group->count, group->candidate_start, group->candidate_target,
                                     group->requested_duration_ms / 1000.0,
                                     group->limits, &bad_joint);
    } else if (ret != 0 && !group->request_cycling && !group->request_fourier) {
        bad_joint = group->count;
    }
    if (ret != 0) {
        console_joint_reject_request(group);
        pthread_mutex_unlock(&group->lock);
        fprintf(stderr, "joint_move: rejected; position or speed/acceleration envelope exceeds limits, member=%zu\n",
                bad_joint);
        return 1;
    }
    group->pending = false;
    if (group->scale_force_pending) {
        group->scale_force_pending = false;
        group->scale_phase = SCALE_PHASE_CONTACT;
    }
    memcpy(group->start, group->candidate_start, group->count * sizeof(*group->start));
    memcpy(group->target, group->candidate_target, group->count * sizeof(*group->target));
    group->fourier_active = group->request_fourier;
    joint_fourier_profile_free(&group->active_profile);
    if (group->fourier_active) {
        group->active_profile = group->request_profile;
        memset(&group->request_profile, 0, sizeof(group->request_profile));
        group->fourier = candidate_fourier;
        group->fourier.initial = group->start;
        memset(&group->fourier_info, 0, sizeof(group->fourier_info));
    } else {
        group->trajectory = candidate;
        group->trajectory.start = group->start;
        group->trajectory.target = group->target;
    }
    group->cycling = group->request_cycling;
    if (group->cycling) {
        group->cycle = candidate_cycle;
        group->cycle.initial = group->start;
        memset(&group->cycle_info, 0, sizeof(group->cycle_info));
    }
    group->phase = JOINT_GROUP_MOVING;
    for (size_t i = 0u; i < group->count; ++i)
        joint_hold_reset(&group->members[i].hold_filter);
    group->trajectory_id++;
    pthread_mutex_unlock(&group->lock);
    return 2;
}

static void console_joint_publish(joint_group_control *group, const console_rt_timing *timing)
{
    pthread_mutex_lock(&group->lock);
    group->timing = *timing;
    if (timing->wake_late_us > group->timing_max.wake_late_us)
        group->timing_max.wake_late_us = timing->wake_late_us;
    if (timing->compute_us > group->timing_max.compute_us)
        group->timing_max.compute_us = timing->compute_us;
    if (timing->send_us > group->timing_max.send_us)
        group->timing_max.send_us = timing->send_us;
    for (size_t i = 0u; i < group->count; i++) {
        joint_group_member *joint = &group->members[i];
        joint_group_status *status = &group->status[i];

        *status = (joint_group_status){
            .reply = joint->reply,
            .start_position = group->cycling && i == group->cycle.member ?
                              group->cycle_info.segment_start : group->start[i],
            .goal_position = group->cycling && i == group->cycle.member ?
                             group->cycle_info.segment_target : group->target[i],
            .target = group->position[i],
            .trajectory_velocity = group->velocity[i],
            .trajectory_acceleration = group->acceleration[i],
            .target_velocity = joint->target_velocity,
            .torque = joint->torque,
            .control_velocity = joint->control_velocity,
            .hold_zero_velocity = joint->hold_filter.zero_velocity,
            .hold_integral_frozen = joint->hold_filter.integral_frozen,
            .rms_error = joint->samples != 0u ? sqrt(joint->error_squared_sum / joint->samples) : 0.0,
            .max_error = joint->error_max,
            .feedback_us = joint->feedback_us,
        };
    }
    if (group->fourier_active && group->fourier_info.stage == JOINT_FOURIER_HOLD) {
        group->phase = JOINT_GROUP_HOLDING;
    }
    group->cycles++;
    pthread_mutex_unlock(&group->lock);
}

static void console_joint_log_feedback(joint_group_control *group, uint64_t now,
                                       uint64_t trajectory_us, uint64_t loop_dt_us, bool valid)
{
    if (!joint_feedback_csv_active()) return;
    joint_feedback_context context = {
        .control_us = now, .control_cycle = group->cycles + (valid ? 0u : 1u),
        .trajectory_id = group->trajectory_id,
        .elapsed_us = trajectory_us && now >= trajectory_us ? now - trajectory_us : 0,
        .loop_dt_us = loop_dt_us, .overruns = group->overruns,
        .wake_late_us = group->timing.wake_late_us,
        .compute_us = group->timing.compute_us,
        .send_us = group->timing.send_us,
        .mode = group->fourier_active ? "fourier" : (group->cycling ? "cycle" : "point"),
        .phase = valid ? console_joint_phase_name(group->phase) : "failed",
        .stage = "point", .valid = valid,
    };
    if (group->scale_enabled) {
        context.mode = "scale";
        context.stage = console_scale_phase_name(group->scale_phase);
    } else if (group->cycling) {
        context.stage = group->cycle_info.stage == JOINT_CYCLE_APPROACH ? "approach_first" :
            (group->cycle_info.stage == JOINT_CYCLE_TO_SECOND ? "to_second" : "to_first");
        context.completed_cycles = group->cycle_info.completed_cycles;
    } else if (group->fourier_active) {
        const char *stages[] = {"ramp_in", "periodic", "ramp_out", "holding"};
        context.stage = stages[group->fourier_info.stage];
        context.completed_cycles = group->fourier_info.completed_periods;
    }
    snprintf(context.reason, sizeof(context.reason), "%s", group->reason);
    for (size_t i = 0; i < group->count; i++) {
        joint_group_member *joint = &group->members[i];
        joint_feedback_sample *sample = &group->telemetry[i];
        sample->index = joint->motor.index;
        sample->bus = joint->motor.bus;
        sample->id = joint->motor.id;
        sample->feedback_us = joint->feedback_us;
        sample->position = joint->reply.position;
        sample->velocity = joint->reply.velocity;
        sample->torque_feedback = joint->reply.torque;
        sample->start = group->cycling && i == group->cycle.member ? group->cycle_info.segment_start : group->start[i];
        sample->goal = group->cycling && i == group->cycle.member ? group->cycle_info.segment_target : group->target[i];
        sample->target = group->position[i];
        sample->trajectory_velocity = group->velocity[i];
        sample->trajectory_acceleration = group->acceleration[i];
        sample->target_velocity = joint->target_velocity;
        sample->torque_command = joint->torque;
        sample->integral = joint->integral;
        sample->torque_limit = joint->control.max_torque;
        sample->velocity_limit = joint->control.max_velocity;
        sample->feedback_fresh = joint->feedback_us != joint->logged_feedback_us;
        sample->control_velocity = joint->control_velocity;
        sample->hold_zero_velocity = joint->hold_filter.zero_velocity;
        sample->hold_integral_frozen = joint->hold_filter.integral_frozen;
        sample->pid_torque = joint->pid_torque;
        sample->gravity_torque = joint->gravity_torque;
        sample->force_torque = joint->force_torque;
        sample->torque_unclamped = joint->torque_unclamped;
        sample->integral_limited = joint->integral_limited;
    }
    if (joint_feedback_csv_record(group->name, group->count, &context, group->telemetry)) {
        for (size_t i = 0; i < group->count; i++) group->members[i].logged_feedback_us = group->members[i].feedback_us;
    }
}

/* Only the worker changes phases. The console queues a descent or requests a
 * stop. A completed approach alone must never arm the force controller. */
static void console_scale_reset_controller(joint_group_control *group)
{
    for (size_t i = 0; i < group->count; ++i) {
        joint_group_member *joint = &group->members[i];
        joint->integral = 0.0;
        joint->target_velocity = 0.0;
        joint->integrated_us = 0u; /* Recompute even if there is no new frame this tick. */
    }
}

static bool console_scale_stationary(const joint_group_control *group)
{
    for (size_t i = 0; i < group->count; ++i)
        if (fabs(group->members[i].reply.velocity) > 0.1) return false;
    return true;
}

/* Lock held. Discard the previous descent/force reference on exit. Hold the
 * measured pose while braking, then plan a fresh rest-to-rest quintic. */
static int console_scale_plan_exit(joint_group_control *group, scale_phase phase,
                                    uint64_t now, uint64_t *trajectory_us)
{
    double duration_s = SCALE_CONTACT_DURATION_MS / 1000.0;
    size_t bad;
    for (size_t i = 0; i < group->count; ++i) {
        const double q = group->members[i].reply.position;
        const double goal = phase == SCALE_PHASE_RETRACT ? group->scale_approach[i] : q;
        const double distance = fabs(goal - q);
        group->start[i] = q;
        group->target[i] = goal;
        /* Leave margin for rounding at the analytic peak limits. */
        duration_s = fmax(duration_s, 1.88 * distance / group->limits[i].velocity_max);
        duration_s = fmax(duration_s, sqrt(5.78 * distance / group->limits[i].acceleration_max));
    }
    if (duration_s > CONSOLE_CONTROL_MAX_DURATION_MS / 1000.0 ||
        joint_trajectory_init(&group->trajectory, group->count, group->start,
                              group->target, duration_s, group->limits, &bad) != 0)
        return -1;
    console_scale_reset_controller(group);
    if (group->scale_phase == SCALE_PHASE_GUARD) group->reason[0] = '\0';
    group->scale_phase = phase;
    group->scale_command_n = group->scale_force_n = 0.0;
    group->phase = phase == SCALE_PHASE_GUARD ? JOINT_GROUP_HOLDING : JOINT_GROUP_MOVING;
    group->trajectory_id++;
    *trajectory_us = now;
    return 0;
}

static double console_scale_ramp(uint64_t elapsed_us, uint64_t duration_us)
{
    const double s = fmin(1.0, (double)elapsed_us / duration_us);
    return s * s * (3.0 - 2.0 * s);
}

static int console_scale_step(joint_group_control *group, uint64_t now,
                               uint64_t *trajectory_us)
{
    int result = 0;
    bool exit_force = false;
    pthread_mutex_lock(&group->lock);
    const double elapsed_s = (now - *trajectory_us) / 1e6;
    const bool arrived = elapsed_s >= group->trajectory.duration_s;
    /* A command can be queued between prepare_trajectory and this call. */
    if (group->scale_stop_requested && !group->scale_force_pending) {
        group->scale_stop_requested = false;
        if (group->scale_phase == SCALE_PHASE_FORCE && group->scale_command_n > 0.0) {
            group->scale_phase = SCALE_PHASE_UNLOAD;
            group->scale_release_n = group->scale_command_n;
            group->scale_ramp_us = now;
            group->scale_force_n = 0.0;
        } else {
            exit_force = true;
        }
    }
    if (!exit_force && group->scale_phase == SCALE_PHASE_CONTACT && arrived) {
        console_scale_reset_controller(group);
        group->scale_phase = SCALE_PHASE_FORCE;
        group->scale_ramp_us = now;
    }
    if (group->scale_phase == SCALE_PHASE_FORCE) {
        group->scale_command_n = group->scale_force_n *
            console_scale_ramp(now - group->scale_ramp_us, SCALE_RAMP_US);
    } else if (group->scale_phase == SCALE_PHASE_UNLOAD) {
        group->scale_command_n = group->scale_release_n *
            (1.0 - console_scale_ramp(now - group->scale_ramp_us, SCALE_UNLOAD_US));
        exit_force = now - group->scale_ramp_us >= SCALE_UNLOAD_US;
    } else if (group->scale_phase == SCALE_PHASE_BRAKE) {
        if (console_scale_stationary(group)) exit_force = true;
        else if (arrived) result = -1;
    } else if (group->scale_phase == SCALE_PHASE_RETRACT && arrived) {
        group->scale_phase = SCALE_PHASE_APPROACH;
    }
    if (exit_force) {
        result = console_scale_plan_exit(group, console_scale_stationary(group) ?
            SCALE_PHASE_RETRACT : SCALE_PHASE_BRAKE, now, trajectory_us);
    }
    pthread_mutex_unlock(&group->lock);
    return result;
}

/* Only vertical displacement from the taught TCP trips the position guard.
 * Reject invalid coordinates on every axis during force and unloading. */
static const char *console_scale_guard(const joint_group_control *group, const double p[3])
{
    const double dz = p[2] - group->scale_contact_z_m;
    if (!isfinite(p[0]) || !isfinite(p[1]) || !isfinite(dz)) return "invalid_tcp";
    if (dz < -SCALE_MAX_SINK_M) return "tcp_below_taught_point";
    if (dz > SCALE_MAX_RISE_M) return "tcp_above_taught_point";
    for (size_t i = 0; i < group->count; i++) {
        const joint_group_member *joint = &group->members[i];
        if (fabs(joint->reply.velocity) > fmin(SCALE_MAX_SPEED_RAD_S,
                                               joint->motion_limit.velocity_max))
            return "scale_joint_speed";
    }
    return NULL;
}

static int console_scale_torque(joint_group_member *joint, size_t i,
                                 double gravity, double force)
{
    /* Force/unload keeps its existing raw-velocity viscous damping path. */
    joint_hold_reset(&joint->hold_filter);
    joint->control_velocity = joint->reply.velocity;
    joint->pid_torque = 0.0;
    joint->gravity_torque = gravity;
    joint->force_torque = force;
    joint->integral_limited = false;
    const double total = gravity + force - scale_damping[i] * joint->reply.velocity;
    joint->torque_unclamped = total;
    const double limit = fmin(joint->control.max_torque,
                              fmin(-joint->wire_limits.t_min, joint->wire_limits.t_max));
    if (!isfinite(total) || fabs(total) > limit) return -1;
    joint->torque = (float)total;
    joint->target_velocity = 0.0;
    joint->integral = 0.0;
    return 0;
}

/* Extend group position control without rewriting the shared single-motor PID.
 * Apply one filtered velocity to BOTH position D and speed PI; preserve raw
 * feedback for logging, hard limits and force mode. */
static void console_joint_position_torque(joint_group_member *joint, bool holding,
                                          double target, double velocity,
                                          double dt, double gravity)
{
    bxi_motor_reply control_reply = joint->reply;
    const double limit = fmin(joint->control.max_torque,
                              fmin(-joint->wire_limits.t_min, joint->wire_limits.t_max));
    const double previous_integral = joint->integral;
    double candidate_integral = previous_integral;
    if (!isfinite(gravity) || !isfinite(limit) || limit <= 0.0) {
        joint->torque = NAN; /* Let the worker's existing fault path stop the group. */
        return;
    }
    control_reply.velocity = (float)joint_hold_velocity(&joint->hold_filter, holding,
        target, velocity, joint->reply.position, joint->reply.velocity,
        ((double)joint->wire_limits.p_max - joint->wire_limits.p_min) / 65535.0,
        ((double)joint->wire_limits.v_max - joint->wire_limits.v_min) / 4095.0,
        joint->feedback_us);
    joint->control_velocity = control_reply.velocity;
    double pid = console_control_torque(&joint->control, &control_reply,
        target, velocity, dt, &candidate_integral, &joint->target_velocity);
    const double proportional = joint->control.gains.velocity_kp *
                                (joint->target_velocity - control_reply.velocity);
    joint->integral_limited = false;
    if (joint->hold_filter.integral_frozen) {
        candidate_integral = previous_integral;
    } else if ((pid + gravity > limit && candidate_integral > previous_integral) ||
               (pid + gravity < -limit && candidate_integral < previous_integral)) {
        /* Reject only updates that push the FINAL output further into
         * saturation. Opposite updates remain available to unwind it. */
        candidate_integral = previous_integral;
        joint->integral_limited = true;
    }
    if (joint->hold_filter.integral_frozen || joint->integral_limited)
        pid = fmin(fmax(proportional + candidate_integral,
                        -joint->control.max_torque), joint->control.max_torque);
    joint->integral = candidate_integral;
    joint->pid_torque = pid;
    joint->gravity_torque = gravity;
    joint->force_torque = 0.0;
    joint->torque_unclamped = pid + gravity;
    joint->torque = (float)fmin(fmax(joint->torque_unclamped, -limit), limit);
}

/* A queued TX is not evidence of a state change. First stop every member,
 * then let the last ordinary MIT replies expire before polling only DISABLE.
 * AUX reports the FSM bit. NTC has no command echo or enable bit, so infer
 * software state only after replies in two separate disable-only rounds. */
static bool console_joint_disabled(const joint_group_member *joint)
{
    return joint->disable_replies >= (joint->aux_enabled ? 1u : 2u);
}

static void console_joint_collect_disable(joint_group_control *group, uint64_t deadline)
{
    rx_can_frame frame;
    for (size_t n = 0; n < FRAME_RING_SIZE &&
         frame_ring_pop(&group->state->frames, &frame, 0u); ++n) {
        if (frame.len != BXI_MOTOR_MIT_LEN || frame.monotonic_us >= deadline) continue;
        for (size_t i = 0; i < group->count; ++i) {
            joint_group_member *joint = &group->members[i];
            if (!joint->disable_sent_us || frame.monotonic_us < joint->disable_sent_us ||
                frame.bus != joint->motor.bus || !mit_reply_frame_matches(&frame, joint->motor.id))
                continue;
            bxi_motor_reply reply;
            int ret = joint->aux_enabled ?
                bxi_motor_unpack_reply(frame.data, frame.len, &joint->wire_limits, &reply) :
                bxi_motor_unpack_reply_legacy_ntc(frame.data, frame.len, &joint->wire_limits, &reply);
            if (ret || !isfinite(reply.position) || !isfinite(reply.velocity) ||
                !isfinite(reply.torque)) break;
            if (!joint->aux_enabled) {
                ++joint->disable_replies;
                joint->disable_sent_us = 0u; /* Ignore duplicates in this round. */
            } else if (reply.aux_valid && reply.aux_payload_valid && reply.aux_id == 0x7u) {
                joint->disable_replies = (reply.aux_payload & (1u << 4)) ? 0u : 1u;
            }
            break;
        }
    }
}

static bool console_joint_disable_group(joint_group_control *group)
{
    for (size_t i = 0; i < group->count; ++i) {
        group->members[i].disable_replies = 0u;
        for (unsigned int retry = 0; retry < 3u; ++retry)
            if (console_joint_send(group, i, true) == 0) break;
    }
    /* SIGINT must not bypass the shutdown sequence. */
    const uint64_t drain_until = monotonic_time_us() + CONSOLE_CONTROL_FEEDBACK_TIMEOUT_US;
    struct timespec drain = {(time_t)(drain_until / 1000000u),
                             (long)(drain_until % 1000000u) * 1000L};
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &drain, NULL) == EINTR) {}
    frame_ring_clear(&group->state->frames);
    for (unsigned int round = 0; round < 16u; ++round) {
        bool pending = false;
        for (size_t i = 0; i < group->count; ++i) {
            joint_group_member *joint = &group->members[i];
            if (console_joint_disabled(joint)) continue;
            pending = true;
            joint->disable_sent_us = monotonic_time_us();
            if (console_joint_send(group, i, true) != 0) joint->disable_sent_us = 0u;
        }
        if (!pending) break;
        const uint64_t deadline = monotonic_time_us() + 3000u;
        usleep(3000u);
        console_joint_collect_disable(group, deadline);
    }
    size_t legacy = 0, fsm = 0;
    for (size_t i = 0; i < group->count; ++i) {
        const joint_group_member *joint = &group->members[i];
        motor_runtime *runtime = &group->state->motors[joint->slot];
        /* The RX callback owns the AUX enable bit. Never overwrite a newer
         * enabled FSM with an earlier disabled frame from the ring. */
        if (!console_joint_disabled(joint) || (joint->aux_enabled && runtime->enabled)) {
            runtime->disable_unconfirmed = true;
            fprintf(stderr, "joint_stop: disable unconfirmed index=%02u bus=%u id=%u (%s)\n",
                    joint->motor.index, joint->motor.bus, joint->motor.id,
                    joint->aux_enabled ? "no disabled FSM" : "missing legacy MIT replies");
            continue;
        }
        if (!joint->aux_enabled) runtime->enabled = false;
        runtime->disable_unconfirmed = false;
        if (joint->aux_enabled) ++fsm;
        else ++legacy;
    }
    fprintf(stderr, "joint_stop: disabled by FSM=%zu, inferred from legacy MIT replies=%zu, "
            "unconfirmed=%zu\n", fsm, legacy, group->count - fsm - legacy);
    return fsm + legacy == group->count;
}

static void *console_joint_worker(void *argument)
{
    joint_group_control *group = argument;
    uint64_t first_us;
    uint64_t next_us;
    uint64_t trajectory_us = 0u;
    uint64_t previous_loop_us = 0u;
    uint64_t loop_dt_us = 0u;
    bool acquired = false;
    bool failed = false;

    /* Startup is acknowledged before any control frame or feedback deadline.
     * The parent prepares process memory before creating this thread. */
    console_rt_thread_status status;
    char startup_error[192];
    int startup_result = console_rt_apply_thread(&group->rt_config, &status,
                                                  startup_error, sizeof startup_error);
    pthread_mutex_lock(&group->lock);
    group->rt_status = status;
    group->startup_result = startup_result;
    snprintf(group->startup_error, sizeof group->startup_error, "%s", startup_error);
    group->startup_done = true;
    if (startup_result) {
        snprintf(group->reason, sizeof group->reason, "rt_setup_failed");
        group->phase = JOINT_GROUP_FAILED;
        group->active = false;
    }
    pthread_cond_signal(&group->startup_cond);
    pthread_mutex_unlock(&group->lock);
    if (startup_result) return NULL;
    first_us = monotonic_time_us();
    next_us = first_us;

    while (!stop_requested) {
        uint64_t now;
        uint64_t wake_us;
        uint64_t send_begin_us;
        console_rt_timing timing = {0};
        bool stopping;

        pthread_mutex_lock(&group->lock);
        stopping = group->stop;
        pthread_mutex_unlock(&group->lock);
        if (stopping) {
            break;
        }
        console_control_sleep_until(next_us);
        now = monotonic_time_us();
        wake_us = now;
        timing.wake_late_us = now > next_us ? now - next_us : 0;
        loop_dt_us = previous_loop_us ? now - previous_loop_us : 0;
        previous_loop_us = now;
        for (size_t i = 0; i < group->count; i++) {
            group->telemetry[i].control_updated = false;
            group->telemetry[i].control_dt_us = 0;
            group->telemetry[i].send_status = 0;
        }
        next_us += CONSOLE_CONTROL_PERIOD_US;
        if (next_us <= now) {
            next_us = now + CONSOLE_CONTROL_PERIOD_US;
            pthread_mutex_lock(&group->lock);
            group->overruns++;
            pthread_mutex_unlock(&group->lock);
        }
        if (console_joint_collect(group, first_us) != 0) {
            failed = true;
            break;
        }
        now = monotonic_time_us();
        if (!console_joint_fresh(group, now)) {
            if (acquired || now - first_us >= CONSOLE_CONTROL_FEEDBACK_TIMEOUT_US) {
                console_joint_reason(group, "feedback_timeout");
                failed = true;
                break;
            }
            /* Bootstrap feedback using the last reported, limited torque.
             * No position target is issued until every member replies. */
        } else {
            int planned;

            planned = console_joint_prepare_trajectory(group);
            if (!acquired && planned != 2) {
                console_joint_reason(group, "initial_target_rejected");
                failed = true;
                break;
            }
            if (planned == 2) {
                trajectory_us = now;
            }
            acquired = true;
            if (group->scale_enabled && console_scale_step(group, now, &trajectory_us) != 0) {
                console_joint_reason(group, "scale_brake_or_retract_failed");
                failed = true;
                break;
            }
            double elapsed_s = (now - trajectory_us) / 1000000.0;
            double gravity_torque[ARM_DYNAMICS_CONTROLLED_JOINTS] = {0.0};
            double scale_force_torque[ARM_DYNAMICS_CONTROLLED_JOINTS] = {0.0};
            double model_q[ELF3_MODEL_JOINT_COUNT] = {0.0};
            bool scale_force_active = group->scale_phase == SCALE_PHASE_FORCE ||
                                      group->scale_phase == SCALE_PHASE_UNLOAD;
            int sample_result;
            if (group->fourier_active) {
                joint_fourier_sample_info info;
                sample_result = joint_fourier_sample(&group->fourier, elapsed_s, group->position,
                                                       group->velocity, group->acceleration, &info);
                if (sample_result == 0) {
                    pthread_mutex_lock(&group->lock);
                    group->fourier_info = info;
                    pthread_mutex_unlock(&group->lock);
                }
            } else if (group->cycling) {
                joint_cycle_sample_info info;
                sample_result = joint_cycle_sample(&group->cycle, elapsed_s, group->position,
                                                     group->velocity, group->acceleration, &info);
                if (sample_result == 0) {
                    pthread_mutex_lock(&group->lock);
                    group->cycle_info = info;
                    pthread_mutex_unlock(&group->lock);
                }
            } else {
                sample_result = joint_trajectory_sample(&group->trajectory, elapsed_s,
                                                         group->position, group->velocity,
                                                         group->acceleration);
            }
            if (sample_result != 0) {
                console_joint_reason(group, "invalid_reference");
                failed = true;
                break;
            }
            if (!group->cycling && !group->fourier_active &&
                elapsed_s >= group->trajectory.duration_s) {
                pthread_mutex_lock(&group->lock);
                group->phase = JOINT_GROUP_HOLDING;
                pthread_mutex_unlock(&group->lock);
            }
            /* Enforce the original hard limits before any guard can rebase the target. */
            for (size_t i = 0; i < group->count; ++i) {
                const joint_group_member *joint = &group->members[i];
                if (joint->reply.position < joint->motion_limit.position_min ||
                    joint->reply.position > joint->motion_limit.position_max ||
                    fabs(group->position[i] - joint->reply.position) > joint->tracking_error_max) {
                    console_joint_reason(group, "position_or_tracking_limit index=%02u",
                                         joint->motor.index);
                    failed = true;
                    break;
                }
            }
            if (failed) break;
            if (group->pinocchio_gravity) {
                char dynamics_error[256] = {0};
                for (size_t i = 0u; i < group->model_q_count; ++i) {
                    size_t slot = 0u;
                    const motor_map_entry *motor =
                        console_motor_by_index(group->state, (unsigned int)i, &slot);
                    if (motor == NULL || group->state->motors[slot].last_reply_us == 0u ||
                        !isfinite(group->state->motors[slot].last_reply.position)) {
                        console_joint_reason(group,
                                             "Pinocchio gravity: missing full-model feedback index=%zu",
                                             i);
                        failed = true;
                        break;
                    }
                    model_q[i] = group->state->motors[slot].last_reply.position;
                }
                if (failed) break;
                /* The left-arm group reply is the freshest sample for the seven
                 * controlled joints. The model order is indices 15 through 21. */
                for (size_t i = 0u; i < group->count; ++i) {
                    model_q[15u + i] = group->members[i].reply.position;
                }
                if (arm_dynamics_compute_gravity(group->dynamics, model_q,
                                                 group->model_q_count, gravity_torque,
                                                 dynamics_error, sizeof(dynamics_error)) != 0) {
                    console_joint_reason(group, "Pinocchio gravity: %s", dynamics_error);
                    failed = true;
                    break;
                }
                if (scale_force_active) {
                    double tcp[3], rotation[9];
                    if (arm_dynamics_compute_tcp_pose(group->dynamics, model_q,
                            group->model_q_count, tcp, rotation, dynamics_error,
                            sizeof(dynamics_error)) != 0) {
                        console_joint_reason(group, "Pinocchio TCP pose: %s", dynamics_error);
                        failed = true;
                        break;
                    }
                    const char *trip = console_scale_guard(group, tcp);
                    if (trip) {
                        pthread_mutex_lock(&group->lock);
                        int result = console_scale_plan_exit(group, SCALE_PHASE_GUARD,
                                                             now, &trajectory_us);
                        snprintf(group->reason, sizeof group->reason, "%s", trip);
                        pthread_mutex_unlock(&group->lock);
                        if (result || joint_trajectory_sample(&group->trajectory, 0.0,
                                group->position, group->velocity, group->acceleration)) {
                            console_joint_reason(group, "scale_guard_hold_failed");
                            failed = true;
                            break;
                        }
                        scale_force_active = false;
                        fprintf(stderr, "joint_scale: %s, force cancelled, holding measured pose\n", trip);
                    }
                }
                if (scale_force_active) {
                    const double force_xyz[3] = {0.0, 0.0, -group->scale_command_n};
                    if (arm_dynamics_compute_tcp_force_torque(
                            group->dynamics, model_q, group->model_q_count,
                            force_xyz, scale_force_torque, dynamics_error,
                            sizeof(dynamics_error)) != 0) {
                        console_joint_reason(group, "Pinocchio TCP force: %s",
                                             dynamics_error);
                        failed = true;
                        break;
                    }
                }
            }
            /* Validate/compute every member before transmitting this cycle. */
            for (size_t i = 0u; i < group->count; i++) {
                joint_group_member *joint = &group->members[i];
                double error = group->position[i] - joint->reply.position;
                double dt;

                if (!scale_force_active && joint->feedback_us == joint->integrated_us) {
                    continue;
                }
                dt = joint->integrated_us == 0u ? 0.0 :
                     (joint->feedback_us - joint->integrated_us) / 1000000.0;
                if (scale_force_active) {
                    if (console_scale_torque(joint, i, gravity_torque[i], scale_force_torque[i])) {
                        console_joint_reason(group, "scale_torque_limit index=%02u",
                                             joint->motor.index);
                        failed = true;
                        break;
                    }
                } else {
                    console_joint_position_torque(joint,
                        group->phase == JOINT_GROUP_HOLDING && !group->cycling &&
                        (!group->fourier_active || group->fourier_info.stage == JOINT_FOURIER_HOLD),
                        group->position[i], group->velocity[i], dt,
                        group->pinocchio_gravity ? gravity_torque[i] : 0.0);
                }
                group->telemetry[i].control_updated = true;
                group->telemetry[i].control_dt_us = (uint64_t)llround(dt * 1000000.0);
                joint->integrated_us = joint->feedback_us;
                if (!isfinite(joint->torque) || !isfinite(joint->target_velocity)) {
                    console_joint_reason(group, "nonfinite_control index=%02u",
                             joint->motor.index);
                    failed = true;
                    break;
                }
                joint->error_squared_sum += error * error;
                joint->error_max = fmax(joint->error_max, fabs(error));
                joint->samples++;
            }
        }
        if (failed) {
            break;
        }
        send_begin_us = monotonic_time_us();
        timing.compute_us = send_begin_us - wake_us;
        for (size_t i = 0u; i < group->count; i++) {
            if (console_joint_send(group, i, false) != 0) {
                group->telemetry[i].send_status = -1;
                console_joint_reason(group, "send_error index=%02u",
                         group->members[i].motor.index);
                failed = true;
                break;
            }
            group->telemetry[i].send_status = 1;
        }
        if (failed) {
            break;
        }
        timing.send_us = monotonic_time_us() - send_begin_us;
        console_joint_publish(group, &timing);
        if (acquired) console_joint_log_feedback(group, now, trajectory_us, loop_dt_us, true);
    }
    if (failed) console_joint_log_feedback(group, monotonic_time_us(), trajectory_us, loop_dt_us, false);
    /* Shutdown must still send to ALL selected members after SIGINT or a
     * failure on one member. Do not rely on loops guarded by stop_requested. */
    for (size_t i = 0u; i < group->count; i++) {
        group->members[i].torque = 0.0f;
        if (console_joint_send(group, i, false) != 0) {
            failed = true;
        }
    }
    bool disabled = console_joint_disable_group(group);
    if (!disabled) failed = true;
    pthread_mutex_lock(&group->lock);
    group->scale_phase = SCALE_PHASE_NONE;
    group->scale_force_pending = group->scale_stop_requested = false;
    group->scale_command_n = group->scale_force_n = 0.0;
    for (size_t i = 0; i < group->count; ++i) {
        group->status[i].torque = 0.0;
        group->status[i].target_velocity = 0.0;
    }
    group->phase = failed ? JOINT_GROUP_FAILED : JOINT_GROUP_STOPPED;
    if (group->reason[0] == '\0') {
        snprintf(group->reason, sizeof(group->reason), "%s",
                 !disabled ? "disable_unconfirmed" :
                 failed ? "shutdown_send_error" : (stop_requested ? "interrupted" : "requested_stop"));
    }
    group->active = false;
    pthread_mutex_unlock(&group->lock);
    fprintf(stderr, "\njoint_move: group=%s %s reason=%s\n",
            group->name, failed ? "failed" : "stopped", group->reason);
    return NULL;
}

static void console_joint_stop(flash_state *state)
{
    joint_group_control *group = state->joint_group;

    if (group != NULL && !group->joined) {
        pthread_mutex_lock(&group->lock);
        group->stop = true;
        pthread_mutex_unlock(&group->lock);
        pthread_join(group->thread, NULL);
        group->joined = true;
        state->show_can_output = group->previous_can_output;
        state->show_motor_input = group->previous_motor_input;
    }
}

static void console_joint_destroy(flash_state *state)
{
    console_joint_stop(state);
    console_joint_free(state->joint_group);
    state->joint_group = NULL;
}

/* Caller holds group->lock, or no worker has been started yet. */
static int console_joint_store_request(joint_group_control *group, size_t count,
                                        const double *values, unsigned int duration_ms,
                                        bool relative, const console_joint_cycle_request *cycle,
                                        const console_joint_fourier_request *fourier,
                                        joint_fourier_profile *profile)
{
    size_t member = group->count;

    if (cycle != NULL) {
        for (size_t i = 0u; i < group->count; i++) {
            if (group->members[i].motor.index == cycle->index) {
                member = i;
                break;
            }
        }
        if (member == group->count) {
            fprintf(stderr, "joint_cycle: index=%02u is not a member of group=%s\n",
                    cycle->index, group->name);
            return -1;
        }
    } else if (fourier == NULL && (count != group->count || values == NULL)) {
        fprintf(stderr, "joint_move: group %s requires %zu values, got %zu\n",
                group->name, group->count, count);
        return -1;
    }
    group->request_cycling = cycle != NULL;
    group->request_fourier = fourier != NULL;
    joint_fourier_profile_free(&group->request_profile);
    if (fourier != NULL) {
        group->request_profile = *profile;
        memset(profile, 0, sizeof(*profile));
        group->request_period_s = fourier->period_ms / 1000.0;
        group->request_repetitions = fourier->repetitions;
    }
    if (cycle != NULL) {
        group->request_cycle_member = member;
        group->request_cycle_first = cycle->first;
        group->request_cycle_second = cycle->second;
    } else if (fourier == NULL) {
        memcpy(group->request, values, count * sizeof(*values));
    }
    group->requested_duration_ms = duration_ms;
    group->relative = relative;
    group->pending = true;
    return 0;
}

/* Read files before taking the worker's mutex; disk IO must not stall holding. */
static int console_joint_read_fourier(const joint_group_control *group,
                                      const console_joint_fourier_request *request,
                                      joint_fourier_profile *profile)
{
    unsigned int *indices;
    char error[256];
    int ret;

    if (request == NULL) return 0;
    indices = calloc(group->count, sizeof(*indices));
    if (indices == NULL) return -1;
    for (size_t i = 0u; i < group->count; i++) indices[i] = group->members[i].motor.index;
    ret = joint_fourier_profile_load(request->path, group->count, indices, profile, error, sizeof(error));
    free(indices);
    if (ret != 0) fprintf(stderr, "joint_fourier: %s\n", error);
    return ret;
}

static int console_joint_submit_extended(flash_state *state, const char *config_path,
                                         const char *name, size_t count, const double *values,
                                         unsigned int duration_ms, bool relative,
                                         const console_joint_cycle_request *cycle,
                                         const console_joint_fourier_request *fourier)
{
    joint_group_control *group = state->joint_group;
    joint_fourier_profile profile = {0};
    int error;

    if ((cycle == NULL && fourier == NULL && (count == 0u || values == NULL)) ||
        (cycle != NULL && fourier != NULL) || duration_ms == 0u ||
        duration_ms > CONSOLE_CONTROL_MAX_DURATION_MS) {
        return -1;
    }
    if (fourier != NULL && (fourier->path == NULL || fourier->period_ms == 0u ||
                           fourier->period_ms > CONSOLE_CONTROL_MAX_DURATION_MS)) return -1;
    if (cycle != NULL && (!isfinite(cycle->first) || !isfinite(cycle->second) ||
                          cycle->first == cycle->second)) {
        return -1;
    }
    for (size_t i = 0u; cycle == NULL && fourier == NULL && i < count; i++) {
        if (!isfinite(values[i])) {
            return -1;
        }
    }
    if (console_joint_active(state)) {
        if (console_joint_read_fourier(group, fourier, &profile) != 0) return -1;
        pthread_mutex_lock(&group->lock);
        if (group->phase != JOINT_GROUP_HOLDING || group->pending || group->scale_enabled ||
            strcmp(group->name, name) != 0) {
            pthread_mutex_unlock(&group->lock);
            joint_fourier_profile_free(&profile);
            fprintf(stderr, "joint_move: busy; wait for holding or use joint_stop\n");
            return -1;
        }
        int ret = console_joint_store_request(group, count, values, duration_ms, relative,
                                               cycle, fourier, &profile);
        pthread_mutex_unlock(&group->lock);
        joint_fourier_profile_free(&profile);
        return ret;
    }
    console_joint_destroy(state);
    group = console_joint_load_group(state, config_path, name);
    if (group == NULL) {
        return -1;
    }
    char rt_error[192];
    if (console_rt_config_read(&group->rt_config, rt_error, sizeof rt_error) != 0) {
        fprintf(stderr, "joint_move: %s\n", rt_error);
        console_joint_free(group);
        return -1;
    }
    if (console_joint_read_fourier(group, fourier, &profile) != 0 ||
        console_joint_store_request(group, count, values, duration_ms, relative,
                                      cycle, fourier, &profile) != 0) {
        joint_fourier_profile_free(&profile);
        console_joint_free(group);
        return -1;
    }
    if (g_scale_submit == SCALE_SUBMIT_APPROACH) {
        if (!g_scale_teach.valid || strcmp(name, "left_arm") != 0 ||
            group->count != ARM_DYNAMICS_CONTROLLED_JOINTS) {
            g_scale_submit = SCALE_SUBMIT_NONE;
            joint_fourier_profile_free(&profile);
            console_joint_free(group);
            fprintf(stderr, "joint_scale_approach: no valid left-arm teaching data\n");
            return -1;
        }
        for (size_t i = 0; i < group->count; ++i) {
            if (group->members[i].motor.index != 15u + i) {
                fprintf(stderr, "joint_scale_approach: expected left_arm order 15..21\n");
                console_joint_free(group);
                return -1;
            }
        }
        group->scale_enabled = true;
        group->scale_phase = SCALE_PHASE_APPROACH;
        group->scale_contact_z_m = g_scale_teach.tcp_position[2];
        memcpy(group->scale_contact, g_scale_teach.q_contact + 15u,
               sizeof(group->scale_contact));
        memcpy(group->scale_approach, g_scale_teach.q_approach,
               sizeof(group->scale_approach));
        group->pinocchio_gravity = true;
        if (group->dynamics == NULL &&
            arm_dynamics_create(&group->dynamics, console_scale_urdf_path(),
                                elf3_model_pinocchio_joints,
                                ELF3_MODEL_JOINT_COUNT,
                                elf3_left_arm_pinocchio_joints,
                                rt_error, sizeof(rt_error)) != 0) {
            g_scale_submit = SCALE_SUBMIT_NONE;
            joint_fourier_profile_free(&profile);
            console_joint_free(group);
            fprintf(stderr, "joint_scale_approach: Pinocchio model: %s\n", rt_error);
            return -1;
        }
        group->model_q_count = ELF3_MODEL_JOINT_COUNT;
    }
    g_scale_submit = SCALE_SUBMIT_NONE;
    if (console_require_power(state) != 0) {
        console_joint_free(group);
        return -1;
    }
    for (size_t i = 0u; i < group->count; i++) {
        joint_group_member *joint = &group->members[i];
        motor_runtime *runtime = &state->motors[joint->slot];

        if (!runtime->online || !motor_ready_for_control(runtime)) {
            fprintf(stderr, "joint_move: index=%02u must be online and enabled\n", joint->motor.index);
            console_joint_free(group);
            return -1;
        }
        joint->aux_enabled = runtime->mit_aux_enabled;
        /* A limited last reported torque reduces the bootstrap discontinuity;
         * it is never used as the position origin or accepted as fresh data. */
        if (mit_reply_identifier_matches(runtime->last_reply.motor_id, joint->motor.id) &&
            isfinite(runtime->last_reply.torque)) {
            joint->torque = fminf(fmaxf(runtime->last_reply.torque, -joint->control.max_torque),
                                  joint->control.max_torque);
        }
        joint->integral = joint->torque;
    }
    group->phase = JOINT_GROUP_ACQUIRING;
    group->active = true;
    group->previous_can_output = state->show_can_output;
    group->previous_motor_input = state->show_motor_input;
    state->show_can_output = false;
    state->show_motor_input = false;
    state->joint_group = group;
    if (console_rt_prepare_process(&group->rt_config, rt_error, sizeof rt_error) != 0) {
        fprintf(stderr, "joint_move: RT preparation failed: %s\n", rt_error);
        state->show_can_output = group->previous_can_output;
        state->show_motor_input = group->previous_motor_input;
        state->joint_group = NULL;
        console_joint_free(group);
        return -1;
    }
    error = pthread_create(&group->thread, NULL, console_joint_worker, group);
    if (error != 0) {
        state->show_can_output = group->previous_can_output;
        state->show_motor_input = group->previous_motor_input;
        state->joint_group = NULL;
        console_joint_free(group);
        fprintf(stderr, "joint_move: pthread_create: %s\n", strerror(error));
        return -1;
    }
    pthread_mutex_lock(&group->lock);
    while (!group->startup_done) pthread_cond_wait(&group->startup_cond, &group->lock);
    int startup_result = group->startup_result;
    pthread_mutex_unlock(&group->lock);
    if (startup_result != 0) {
        console_joint_stop(state);
        fprintf(stderr, "joint_move: RT setup failed; no group control frames sent: %s\n",
                group->startup_error);
        return -1;
    }
    console_rt_print_status(&group->rt_status);
    if (fourier != NULL) {
        printf("joint_fourier: group=%s count=%zu period_ms=%u ramp_ms=%u repetitions=%u; "
               "0 repetitions means continuous; finite run ramps out then holds\n",
               name, group->count, fourier->period_ms, duration_ms, fourier->repetitions);
    } else if (cycle != NULL) {
        printf("joint_cycle: group=%s count=%zu index=%02u first=%g second=%g leg_ms=%u; "
               "approach first, then repeat until joint_stop\n",
               name, group->count, cycle->index, cycle->first, cycle->second, duration_ms);
    } else {
        printf("joint_move: group=%s count=%zu duration_ms=%u acquiring fresh feedback; holds after arrival\n",
               name, group->count, duration_ms);
    }
    return 0;
}

/* Existing point/cycle API remains available to callers unchanged. */
static int console_joint_submit_request(flash_state *state, const char *config_path,
                                         const char *name, size_t count, const double *values,
                                         unsigned int duration_ms, bool relative,
                                         const console_joint_cycle_request *cycle)
{
    return console_joint_submit_extended(state, config_path, name, count, values,
                                           duration_ms, relative, cycle, NULL);
}

/* Preserve the point-to-point API for relative requests and absolute IK targets. */
static int console_joint_submit(flash_state *state, const char *config_path,
                                 const char *name, size_t count, const double *values,
                                 unsigned int duration_ms, bool relative)
{
    return console_joint_submit_request(state, config_path, name, count, values,
                                         duration_ms, relative, NULL);
}

static void console_joint_status(const flash_state *state)
{
    joint_group_control *group = state->joint_group;
    joint_group_status *snapshot;
    joint_group_phase phase;
    uint64_t cycles;
    uint64_t overruns;
    console_rt_thread_status rt_status;
    console_rt_timing timing, timing_max;
    bool cycling;
    joint_cycle_sample_info cycle_info;
    unsigned int cycle_index;
    double cycle_first, cycle_second, cycle_leg_s;
    bool fourier_active;
    bool scale_enabled;
    scale_phase scale_phase_snapshot;
    double scale_command_n;
    double scale_force_n;
    size_t harmonics;
    double period_s, ramp_s;
    uint64_t repetitions;
    joint_fourier_sample_info fourier_info;
    char reason[96];
    uint64_t now = monotonic_time_us();

    if (group == NULL) {
        printf("joint_status: idle\n");
        return;
    }
    snapshot = calloc(group->count, sizeof(*snapshot));
    if (snapshot == NULL) {
        return;
    }
    pthread_mutex_lock(&group->lock);
    memcpy(snapshot, group->status, group->count * sizeof(*snapshot));
    phase = group->phase;
    cycles = group->cycles;
    overruns = group->overruns;
    rt_status = group->rt_status;
    timing = group->timing;
    timing_max = group->timing_max;
    cycling = group->cycling;
    cycle_info = group->cycle_info;
    cycle_index = cycling ? group->members[group->cycle.member].motor.index : 0u;
    cycle_first = group->cycle.first;
    cycle_second = group->cycle.second;
    cycle_leg_s = group->cycle.leg_s;
    fourier_active = group->fourier_active;
    harmonics = group->fourier.harmonics;
    period_s = group->fourier.period_s;
    ramp_s = group->fourier.ramp_s;
    repetitions = group->fourier.repetitions;
    fourier_info = group->fourier_info;
    scale_enabled = group->scale_enabled;
    scale_phase_snapshot = group->scale_phase;
    scale_command_n = group->scale_command_n;
    scale_force_n = group->scale_force_n;
    snprintf(reason, sizeof(reason), "%s", group->reason);
    pthread_mutex_unlock(&group->lock);
    printf("joint_status: group=%s count=%zu phase=%s\n"
           "  cycles=%llu overruns=%llu reason=%s\n",
           group->name, group->count, console_joint_phase_name(phase),
           (unsigned long long)cycles, (unsigned long long)overruns,
           reason[0] != '\0' ? reason : "--");
    console_rt_print_status(&rt_status);
    printf("  timing_us: wake_late=%llu compute=%llu send=%llu\n"
           "  timing_max_us: wake_late=%llu compute=%llu send=%llu\n",
           (unsigned long long)timing.wake_late_us, (unsigned long long)timing.compute_us,
           (unsigned long long)timing.send_us, (unsigned long long)timing_max.wake_late_us,
           (unsigned long long)timing_max.compute_us, (unsigned long long)timing_max.send_us);
    if (cycling) {
        const char *stage = cycle_info.stage == JOINT_CYCLE_APPROACH ? "approach_first" :
                            (cycle_info.stage == JOINT_CYCLE_TO_SECOND ? "to_second" : "to_first");
        printf("joint_cycle: index=%02u first=%g second=%g leg_s=%g stage=%s completed_cycles=%llu\n",
               cycle_index, cycle_first, cycle_second, cycle_leg_s, stage,
               (unsigned long long)cycle_info.completed_cycles);
    }
    if (fourier_active) {
        const char *stages[] = {"ramp_in", "periodic", "ramp_out", "holding"};
        printf("joint_fourier: harmonics=%zu period_s=%g ramp_s=%g\n"
               "  stage=%s phase_s=%.3f completed_periods=%llu repetitions=%llu\n",
               harmonics, period_s, ramp_s, stages[fourier_info.stage], fourier_info.phase_s,
               (unsigned long long)fourier_info.completed_periods, (unsigned long long)repetitions);
    }
    if (scale_enabled) {
        printf("joint_scale: phase=%s force_active=%s target_N=%.3f command_N=%.3f (open loop)\n",
               console_scale_phase_name(scale_phase_snapshot),
               (scale_phase_snapshot == SCALE_PHASE_FORCE ||
                scale_phase_snapshot == SCALE_PHASE_UNLOAD) ? "yes" : "no",
               scale_force_n, scale_command_n);
        if (scale_phase_snapshot == SCALE_PHASE_GUARD)
            printf("  Check arm and scale clearance before joint_scale_force_stop to retract.\n");
    }
    printf("\n  Position [rad]\n");
    printf("%-6s %13s %13s %13s %13s\n", "index", "qA_rad", "qB_rad", "target_rad", "pos_rad");
    for (size_t i = 0u; i < group->count; i++) {
        joint_group_status *s = &snapshot[i];
        printf("%02u     %13.6f %13.6f %13.6f %13.6f\n",
               group->members[i].motor.index, s->start_position, s->goal_position,
               s->target, s->reply.position);
    }
    printf("\n  Velocity [rad/s] and acceleration [rad/s^2]\n");
    printf("%-6s %16s %16s %16s %16s\n", "index", "trajectory_vel", "trajectory_acc", "target_vel", "vel_rad_s");
    for (size_t i = 0u; i < group->count; i++) {
        joint_group_status *s = &snapshot[i];
        printf("%02u     %16.6f %16.6f %16.6f %16.6f\n",
               group->members[i].motor.index, s->trajectory_velocity, s->trajectory_acceleration,
               s->target_velocity, s->reply.velocity);
    }
    printf("\n  Torque [Nm], tracking error [rad] and feedback age [ms]\n");
    printf("%-6s %12s %12s %12s %12s %11s\n", "index", "torque_cmd", "torque_nm", "rms_error", "max_error", "age_ms");
    for (size_t i = 0u; i < group->count; i++) {
        joint_group_status *s = &snapshot[i];
        printf("%02u     %12.6f %12.6f %12.6f %12.6f %11.3f\n",
               group->members[i].motor.index, s->torque, s->reply.torque,
               s->rms_error, s->max_error,
               s->feedback_us != 0u && now >= s->feedback_us ? (now - s->feedback_us) / 1000.0 : -1.0);
    }
    printf("\n  Holding control (raw vel_rad_s above is unchanged)\n");
    printf("%-6s %16s %12s %12s\n", "index", "control_vel", "zero_vel", "I_frozen");
    for (size_t i = 0u; i < group->count; i++) {
        const joint_group_status *s = &snapshot[i];
        printf("%02u     %16.6f %12u %12u\n", group->members[i].motor.index,
               s->control_velocity, s->hold_zero_velocity, s->hold_integral_frozen);
    }
    free(snapshot);
}

static int console_joint_config_path(const flash_state *state, char path[PATH_LEN])
{
    char *slash;

    snprintf(path, PATH_LEN, "%s", state->config_path);
    slash = strrchr(path, '/');
    if (slash != NULL) {
        *++slash = '\0';
    } else {
        path[0] = '\0';
    }
    if (strlen(path) + strlen("joint_groups.csv") >= PATH_LEN) {
        return -1;
    }
    strcat(path, "joint_groups.csv");
    return 0;
}

static int console_joint_cycle_command(flash_state *state, int argc, char **argv)
{
    char config_path[PATH_LEN];
    console_joint_cycle_request request;
    unsigned int duration_ms;
    int ret;

    if (argc != 6 || console_parse_index_arg(argv[2], &request.index) != 0 ||
        console_joint_number(argv[3], &request.first) != 0 ||
        console_joint_number(argv[4], &request.second) != 0 ||
        parse_uint_arg(argv[5], &duration_ms) != 0 ||
        duration_ms == 0u || duration_ms > CONSOLE_CONTROL_MAX_DURATION_MS ||
        request.first == request.second ||
        console_joint_config_path(state, config_path) != 0) {
        printf("usage: joint_cycle <group> <index00> <first_rad> <second_rad> <leg_ms>\n");
        return -1;
    }
    ret = console_joint_submit_request(state, config_path, argv[1], 0u, NULL,
                                        duration_ms, false, &request);
    if (ret != 0) {
        printf("usage: joint_cycle <group> <index00> <first_rad> <second_rad> <leg_ms>\n");
    }
    return ret;
}

static int console_joint_fourier_command(flash_state *state, int argc, char **argv)
{
    char config_path[PATH_LEN];
    console_joint_fourier_request request;
    unsigned int ramp_ms;
    int ret;

    if (argc != 6 || parse_uint_arg(argv[2], &request.period_ms) != 0 ||
        parse_uint_arg(argv[3], &ramp_ms) != 0 ||
        parse_uint_arg(argv[4], &request.repetitions) != 0 ||
        request.period_ms == 0u || request.period_ms > CONSOLE_CONTROL_MAX_DURATION_MS ||
        ramp_ms == 0u || ramp_ms > CONSOLE_CONTROL_MAX_DURATION_MS ||
        console_joint_config_path(state, config_path) != 0) {
        printf("usage: joint_fourier <group> <period_ms> <ramp_ms> <repetitions> <csv_path>\n");
        return -1;
    }
    request.path = argv[5];
    ret = console_joint_submit_extended(state, config_path, argv[1], 0u, NULL,
                                          ramp_ms, false, NULL, &request);
    if (ret != 0) {
        printf("usage: joint_fourier <group> <period_ms> <ramp_ms> <repetitions> <csv_path>\n");
    }
    return ret;
}

static int console_joint_move_command(flash_state *state, int argc, char **argv)
{
    char config_path[PATH_LEN];
    unsigned int duration_ms;
    double *delta;
    size_t count;
    int ret;

    if (argc < 4 || parse_uint_arg(argv[2], &duration_ms) != 0 ||
        duration_ms == 0u || duration_ms > CONSOLE_CONTROL_MAX_DURATION_MS) {
        printf("usage: joint_move <group> <duration_ms> <delta_rad...>\n");
        return -1;
    }
    count = (size_t)argc - 3u;
    delta = calloc(count, sizeof(*delta));
    if (delta == NULL) {
        return -1;
    }
    for (size_t i = 0u; i < count; i++) {
        if (console_joint_number(argv[i + 3u], &delta[i]) != 0) {
            printf("usage: joint_move <group> <duration_ms> <delta_rad...>\n");
            free(delta);
            return -1;
        }
    }
    if (console_joint_config_path(state, config_path) != 0) {
        printf("usage: joint_move <group> <duration_ms> <delta_rad...>\n");
        free(delta);
        return -1;
    }
    ret = console_joint_submit(state, config_path, argv[1], count, delta, duration_ms, true);
    free(delta);
    if (ret != 0) {
        printf("usage: joint_move <group> <duration_ms> <delta_rad...>\n");
    }
    return ret;
}

/* Teach is a single acquisition, never a position/force control stream.
 * An ordinary MIT frame with zero gains/torque can remove active support.
 * Preflight the complete arm before sending the first packet. */
static int console_scale_capture(joint_group_control *group, double *q_model)
{
    uint64_t sent_us[ARM_DYNAMICS_CONTROLLED_JOINTS];
    flash_state *state = group->state;
    if (group->count != ARM_DYNAMICS_CONTROLLED_JOINTS) {
        fprintf(stderr, "joint_scale_teach: expected seven left-arm joints\n");
        return -1;
    }
    for (size_t i = 0; i < group->count; ++i) {
        joint_group_member *joint = &group->members[i];
        const motor_runtime *runtime = &state->motors[joint->slot];
        if (joint->motor.index != 15u + i || motor_may_be_enabled(runtime)) {
            fprintf(stderr, "joint_scale_teach: expected disabled left_arm in order 15..21, "
                    "index=%02u enabled=%d disable_unconfirmed=%d; support arm before disabling\n",
                    joint->motor.index, runtime->enabled, runtime->disable_unconfirmed);
            return -1;
        }
        joint->aux_enabled = runtime->mit_aux_enabled;
        joint->torque = 0.0f;
        joint->feedback_us = 0u;
    }
    /* Keep the full model and the stationary body snapshot from power_on.
     * Never substitute a cached arm value, even if it looks recent. */
    for (size_t i = 0; i < ELF3_MODEL_JOINT_COUNT; ++i) {
        if (i >= 15u && i <= 21u) continue;
        size_t slot;
        const motor_map_entry *m = console_motor_by_index(state, i, &slot);
        if (!m || !state->motors[slot].last_reply_us ||
            !mit_reply_identifier_matches(state->motors[slot].last_reply.motor_id, m->id) ||
            !isfinite(state->motors[slot].last_reply.position)) {
            fprintf(stderr, "joint_scale_teach: missing body MIT position index=%02zu\n", i);
            return -1;
        }
        q_model[i] = state->motors[slot].last_reply.position;
    }

    frame_ring_clear(&state->frames);
    const uint64_t start_us = monotonic_time_us();
    const uint64_t deadline_us = start_us + CONSOLE_CONTROL_FEEDBACK_TIMEOUT_US;
    for (size_t i = 0; i < group->count; ++i) {
        sent_us[i] = monotonic_time_us();
        if (stop_requested || sent_us[i] >= deadline_us ||
            motor_may_be_enabled(&state->motors[group->members[i].slot]) ||
            console_joint_send(group, i, false) != 0) {
            fprintf(stderr, "joint_scale_teach: probe aborted index=%02zu\n", 15u + i);
            return -1;
        }
    }
    while (!stop_requested) {
        if (console_joint_collect_frames(group, start_us, sent_us) != 0) {
            fprintf(stderr, "joint_scale_teach: %s\n", group->reason);
            return -1;
        }
        const uint64_t now = monotonic_time_us();
        if (now >= deadline_us) {
            fprintf(stderr, "joint_scale_teach: MIT snapshot timeout after %llu us, missing/late:",
                    (unsigned long long)(now - start_us));
            for (size_t i = 0; i < group->count; ++i) {
                const joint_group_member *j = &group->members[i];
                if (!j->feedback_us || j->feedback_us >= deadline_us)
                    fprintf(stderr, " %02u(bus=%u,id=%u)", j->motor.index, j->motor.bus, j->motor.id);
            }
            fprintf(stderr, "\n");
            return -1;
        }
        if (console_joint_fresh(group, now)) {
            for (size_t i = 0; i < group->count; ++i) {
                const joint_group_member *j = &group->members[i];
                if (fabs(j->reply.velocity) > 0.1 ||
                    j->reply.position < j->motion_limit.position_min ||
                    j->reply.position > j->motion_limit.position_max) {
                    fprintf(stderr, "joint_scale_teach: index=%02u moving or out of range, "
                            "q=%.6f rad v=%.6f rad/s\n", j->motor.index,
                            j->reply.position, j->reply.velocity);
                    return -1;
                }
                q_model[15u + i] = j->reply.position;
            }
            printf("joint_scale_teach: MIT 7/7 in %llu us, response_us 15..21:",
                   (unsigned long long)(now - start_us));
            for (size_t i = 0; i < group->count; ++i)
                printf(" %llu", (unsigned long long)(group->members[i].feedback_us - sent_us[i]));
            printf("\n");
            return 0;
        }
        console_control_sleep_until(now + 200u);
    }
    return -1;
}

static int console_joint_scale_teach_command(flash_state *state, int argc, char **argv)
{
    double lift_mm = SCALE_DEFAULT_LIFT_MM;
    char config_path[PATH_LEN];
    char error[256] = {0};
    scale_teach_state sample = {0};
    if (console_joint_active(state)) return -1;
    g_scale_teach.valid = false;
    if ((argc != 2 && argc != 3) || strcmp(argv[1], "left_arm") != 0 ||
        (argc == 3 && console_joint_number(argv[2], &lift_mm) != 0) ||
        lift_mm <= 0.0 || lift_mm > 250.0 ||
        console_joint_config_path(state, config_path) != 0) {
        printf("usage: joint_scale_teach left_arm [lift_mm]\n");
        return -1;
    }
    if (console_require_power(state) != 0) return -1;
    joint_group_control *group = console_joint_load_group(state, config_path, "left_arm");
    if (!group) return -1;
    int result = -1;
    sample.lift_m = lift_mm / 1000.0;
    if (!group->dynamics &&
        arm_dynamics_create(&group->dynamics, console_scale_urdf_path(),
                            elf3_model_pinocchio_joints, ELF3_MODEL_JOINT_COUNT,
                            elf3_left_arm_pinocchio_joints, error, sizeof(error)) != 0) {
        fprintf(stderr, "joint_scale_teach: %s\n", error);
        goto done;
    }
    if (console_scale_capture(group, sample.q_contact) != 0) goto done;
    printf("  contact q15..q21:");
    for (size_t i = 0; i < group->count; ++i) printf(" %.6f", sample.q_contact[15u + i]);
    printf("\n");
    if (arm_dynamics_compute_tcp_pose(group->dynamics, sample.q_contact, ELF3_MODEL_JOINT_COUNT,
                                      sample.tcp_position, sample.tcp_rotation, error, sizeof(error)) != 0 ||
        arm_dynamics_compute_vertical_approach(group->dynamics, sample.q_contact,
                                               ELF3_MODEL_JOINT_COUNT, sample.lift_m,
                                               sample.q_approach, error, sizeof(error)) != 0) {
        fprintf(stderr, "joint_scale_teach: %s\n", error);
        goto done;
    }
    for (size_t i = 0; i < group->count; ++i) {
        if (!isfinite(sample.q_approach[i]) ||
            sample.q_approach[i] < group->limits[i].position_min ||
            sample.q_approach[i] > group->limits[i].position_max) {
            fprintf(stderr, "joint_scale_teach: invalid approach index=%02zu\n", 15u + i);
            goto done;
        }
    }
    sample.valid = true;
    g_scale_teach = sample;
    printf("joint_scale_teach: captured left_arm TCP in URDF base frame "
           "p=[%.6f %.6f %.6f] m, lift=%.1f mm\n",
           sample.tcp_position[0], sample.tcp_position[1], sample.tcp_position[2], lift_mm);
    printf("  approach q15..q21:");
    for (size_t i = 0; i < group->count; ++i) printf(" %.6f", sample.q_approach[i]);
    printf("\n");
    result = 0;
done:
    console_joint_free(group);
    return result;
}

static int console_joint_scale_approach_command(flash_state *state, int argc,
                                                char **argv)
{
    char config_path[PATH_LEN];
    unsigned int duration_ms = 1500u;
    int ret;

    if ((argc != 2 && argc != 3) || strcmp(argv[1], "left_arm") != 0 ||
        (argc == 3 && (parse_uint_arg(argv[2], &duration_ms) != 0 ||
                       duration_ms == 0u ||
                       duration_ms > CONSOLE_CONTROL_MAX_DURATION_MS))) {
        printf("usage: joint_scale_approach left_arm [duration_ms]\n");
        return -1;
    }
    if (!g_scale_teach.valid) {
        printf("joint_scale_approach: run joint_scale_teach first\n");
        return -1;
    }
    if (console_joint_active(state)) {
        printf("joint_scale_approach: stop the active joint group first\n");
        return -1;
    }
    if (console_joint_config_path(state, config_path) != 0) {
        fprintf(stderr, "joint_scale_approach: cannot resolve joint_groups.csv\n");
        return -1;
    }
    g_scale_submit = SCALE_SUBMIT_APPROACH;
    ret = console_joint_submit(state, config_path, "left_arm",
                               ARM_DYNAMICS_CONTROLLED_JOINTS,
                               g_scale_teach.q_approach, duration_ms, false);
    g_scale_submit = SCALE_SUBMIT_NONE;
    if (ret != 0) {
        printf("usage: joint_scale_approach left_arm [duration_ms]\n");
        return ret;
    }
    printf("joint_scale_approach: moving above taught scale centre; it will hold "
           "until joint_scale_force or joint_stop\n");
    return 0;
}

static int console_joint_scale_force_command(flash_state *state, int argc,
                                             char **argv)
{
    joint_group_control *group = state->joint_group;
    double force_n;
    int ret;

    if (argc != 3 || strcmp(argv[1], "left_arm") != 0 ||
        console_joint_number(argv[2], &force_n) != 0 || force_n <= 0.0 ||
        force_n > SCALE_MAX_FORCE_N) {
        printf("usage: joint_scale_force left_arm <downward_force_N>\n");
        return -1;
    }
    if (group == NULL || !console_joint_active(state)) {
        printf("joint_scale_force: run joint_scale_approach and wait for holding\n");
        return -1;
    }
    pthread_mutex_lock(&group->lock);
    if (!group->active || !group->scale_enabled || group->phase != JOINT_GROUP_HOLDING ||
        group->pending || group->scale_phase != SCALE_PHASE_APPROACH) {
        pthread_mutex_unlock(&group->lock);
        printf("joint_scale_force: the arm must be holding at the approach point\n");
        return -1;
    }
    ret = console_joint_store_request(
        group, group->count, group->scale_contact, SCALE_CONTACT_DURATION_MS,
        false, NULL, NULL, NULL);
    if (ret == 0) {
        group->scale_force_n = force_n;
        group->scale_force_pending = true;
    }
    pthread_mutex_unlock(&group->lock);
    if (ret != 0) return ret;
    printf("joint_scale_force: moving to the taught point, then ramping to "
           "%.3f N downward (open loop, no position/velocity PI controller); "
           "use joint_scale_force_stop to retract\n",
           force_n);
    return 0;
}

static int console_joint_scale_force_stop_command(flash_state *state, int argc,
                                                  char **argv)
{
    joint_group_control *group = state->joint_group;
    (void)argv;

    if (argc != 1) {
        printf("usage: joint_scale_force_stop\n");
        return -1;
    }
    if (group == NULL || !console_joint_active(state)) {
        printf("joint_scale_force_stop: no active scale group\n");
        return -1;
    }
    pthread_mutex_lock(&group->lock);
    if (!group->active || !group->scale_enabled || (!group->scale_force_pending &&
        group->scale_phase != SCALE_PHASE_CONTACT && group->scale_phase != SCALE_PHASE_FORCE &&
        group->scale_phase != SCALE_PHASE_GUARD)) {
        pthread_mutex_unlock(&group->lock);
        printf("joint_scale_force_stop: scale force is not active\n");
        return -1;
    }
    group->scale_stop_requested = true;
    pthread_mutex_unlock(&group->lock);
    printf("joint_scale_force_stop: unload requested, then retract and hold at approach\n");
    return 0;
}

static int console_feedback_copy_config(const char *source, const char *base, const char *suffix)
{
    char destination[1024];
    char buffer[4096];
    size_t count;
    if (snprintf(destination, sizeof(destination), "%s.%s", base, suffix) >= (int)sizeof(destination)) return -1;
    FILE *input = fopen(source, "rb");
    if (!input) return -1;
    FILE *output = fopen(destination, "wx");
    if (!output) { fclose(input); return -1; }
    int result = 0;
    while ((count = fread(buffer, 1, sizeof(buffer), input)) != 0) {
        if (fwrite(buffer, 1, count, output) != count) { result = -1; break; }
    }
    if (ferror(input)) result = -1;
    fclose(input);
    if (fclose(output) != 0) result = -1;
    return result;
}

static int console_joint_feedback_start(flash_state *state, const char *name)
{
    char config_path[PATH_LEN];
    char metadata_path[1024];
    const char *path;
    if (console_joint_config_path(state, config_path) != 0) return -1;
    bool borrowed = console_joint_active(state);
    if (borrowed && strcmp(state->joint_group->name, name)) {
        fprintf(stderr, "feedback_start: running group is %s\n", state->joint_group->name);
        return -1;
    }
    joint_group_control *group = borrowed ? state->joint_group : console_joint_load_group(state, config_path, name);
    if (!group) return -1;
    unsigned int *indices = calloc(group->count, sizeof(*indices));
    if (!indices) { if (!borrowed) console_joint_free(group); return -1; }
    for (size_t i = 0; i < group->count; i++) indices[i] = group->members[i].motor.index;
    int result = joint_feedback_csv_start(FEEDBACK_CSV_DIRECTORY, name, group->count, indices, &path);
    free(indices);
    if (result != 0) {
        fprintf(stderr, "feedback_start: %s\n", strerror(errno));
        if (!borrowed) console_joint_free(group);
        return -1;
    }
    snprintf(metadata_path, sizeof(metadata_path), "%s.meta.txt", path);
    FILE *metadata = fopen(metadata_path, "wx");
    if (!metadata) {
        joint_feedback_result stopped;
        joint_feedback_csv_stop(&stopped);
        if (!borrowed) console_joint_free(group);
        return -1;
    }
    fprintf(metadata, "schema=joint_feedback_v1\ngroup=%s\ncount=%zu\ncontrol_period_us=%u\n"
            "timestamp=host_CLOCK_MONOTONIC_feedback_receive_us\n"
            "control_us=host_reference_evaluation_time_us\n"
            "coordinates=raw_motor_feedback_output_shaft_rad\n"
            "actual_acceleration=offline_only\n"
            "sampling=one_complete_group_snapshot_per_successful_control_cycle\n"
            "reused_feedback=retain_timestamp_and_feedback_fresh_flag\n"
            "units=rad,rad/s,Nm,microseconds\n"
            "payload=unspecified\n",
            name, group->count, CONSOLE_CONTROL_PERIOD_US);
    fprintf(metadata, "holding_filter=group_position_hold_only\n"
            "holding_settle_us=%u\n"
            "holding_position_span_counts=2\n"
            "holding_release_displacement_counts=3\n"
            "holding_integral_enter_rad=%.12g\n"
            "holding_integral_exit_rad=%.12g\n"
            "raw_velocity=unmodified_MIT_feedback\n"
            "control_velocity=separate_holding_zero_correction\n"
            "total_torque_limit=min_control_and_wire\n",
            JOINT_HOLD_SETTLE_US, JOINT_HOLD_INTEGRAL_ENTER_RAD,
            JOINT_HOLD_INTEGRAL_EXIT_RAD);
    fprintf(metadata, "order,index,bus,id,type,name,position_kp,position_kd,velocity_kp,velocity_ki,torque_limit,velocity_limit\n");
    for (size_t i = 0; i < group->count; i++) {
        joint_group_member *member = &group->members[i];
        motor_control_gains *gains = &member->control.gains;
        fprintf(metadata, "%zu,%u,%u,%u,%s,%s,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", i,
                member->motor.index, member->motor.bus, member->motor.id,
                member->motor.type, member->motor.name, gains->position_kp, gains->position_kd,
                gains->velocity_kp, gains->velocity_ki, member->control.max_torque, member->control.max_velocity);
    }
    result = ferror(metadata) ? -1 : 0;
    if (fclose(metadata) != 0) result = -1;
    if (console_feedback_copy_config(state->config_path, path, "motor_console.yaml") != 0 ||
        console_feedback_copy_config(config_path, path, "joint_groups.csv") != 0) result = -1;
    if (result != 0) {
        joint_feedback_result stopped;
        joint_feedback_csv_stop(&stopped);
        fprintf(stderr, "feedback_start: could not save complete recording metadata\n");
    } else {
        printf("feedback_start: group=%s count=%zu file=%s; records during matching joint-group control\n",
               name, group->count, path);
    }
    if (!borrowed) console_joint_free(group);
    return result;
}
