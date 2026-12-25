/* Exercise the REAL group scheduler with a fake CAN transport. No PCI driver
 * is linked; unexpected hardware initialization/power calls fail the test. */
#define MOTOR_CONSOLE_NO_MAIN
#define FEEDBACK_CSV_DIRECTORY "/tmp/joint-group-unused-feedback"
#include "../src/main.c"

#include <stdatomic.h>

#define CHECK(test) do { if (!(test)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #test); exit(1); \
} } while (0)

static flash_state *fake_state;
static atomic_int drop_index = -1;
static atomic_int old_reply_index = -1;
static bool test_scale_frames;
static atomic_int fail_index = -1;
static atomic_int disabled_index = -1;
static atomic_bool disable_faults;
static atomic_int shoulder_millirad;
/* 0: motor_id in byte0, 1: master_id, 2: mixed firmware in one group. */
static atomic_int reply_id_mode;
static atomic_int tx_count[MOTOR_MAP_MAX];
static atomic_int disable_count[MOTOR_MAP_MAX];

int bxi_pci_init(canfd_rx_call callback, void *arg, int cpu)
{
    (void)callback; (void)arg; (void)cpu;
    CHECK(!"hardware initialization is forbidden in offline tests");
    return -1;
}
int bxi_pci_exit(void) { CHECK(!"unexpected PCI exit"); return -1; }
int motor_pwr_set(unsigned int power) { (void)power; CHECK(!"unexpected power operation"); return -1; }
int motor_pwr_get(void) { CHECK(!"unexpected power read"); return -1; }
int fan_pwr_set(unsigned int power) { (void)power; return -1; }
int led_rgb_set(unsigned int value) { (void)value; return -1; }

static unsigned int quantize(double value, double lower, double upper, unsigned int bits)
{
    return (unsigned int)llround((value - lower) / (upper - lower) * ((1u << bits) - 1u));
}

int canfd_send_packet(canfd_packet *packets, unsigned int count)
{
    CHECK(fake_state != NULL);
    for (unsigned int n = 0u; n < count; n++) {
        canfd_packet *packet = &packets[n];
        const motor_map_entry *motor = find_motor_by_bus_id(fake_state, packet->bus,
                                                           packet->frame.can_id);
        const bxi_motor_limits *limits;
        rx_can_frame frame = {0};
        bool special = true;
        unsigned int p, v, t;

        CHECK(motor != NULL);
        if (test_scale_frames) {
            uint8_t zero[BXI_MOTOR_MIT_LEN];
            CHECK(motor->index >= 15u && motor->index <= 21u);
            bxi_motor_pack_mit(zero, limits_for_entry(fake_state, motor), 0, 0, 0, 0, 0);
            CHECK(packet->frame.len == sizeof zero && !memcmp(packet->frame.data, zero, sizeof zero));
        }
        for (size_t j = 0u; j < 7u; j++) {
            special &= packet->frame.data[j] == 0xffu;
        }
        if (special && packet->frame.data[7] == BXI_MOTOR_CMD_DISABLE) {
            atomic_fetch_add(&disable_count[motor->index], 1);
        } else {
            /* Group output must use torque mode, not motor position gains. */
            CHECK((packet->frame.data[3] & 0x0fu) == 0u && packet->frame.data[4] == 0u);
            CHECK(packet->frame.data[5] == 0u && (packet->frame.data[6] & 0xf0u) == 0u);
            atomic_fetch_add(&tx_count[motor->index], 1);
        }
        if ((int)motor->index == atomic_load(&fail_index)) {
            return -1;
        }
        if ((int)motor->index == atomic_load(&drop_index)) {
            continue;
        }
        limits = limits_for_entry(fake_state, motor);
        double offset = motor->index == 15u ? atomic_load(&shoulder_millirad) / 1000.0 : 0.0;
        p = quantize(0.1 + offset, limits->p_min, limits->p_max, 16u);
        v = quantize(0.0, limits->v_min, limits->v_max, 12u);
        t = quantize(0.0, limits->t_min, limits->t_max, 12u);
        frame.bus = motor->bus;
        frame.can_id = 0x10u | motor->id;
        frame.len = 8u;
        frame.data[0] = motor->id;
        if (atomic_load(&reply_id_mode) == 1 ||
            (atomic_load(&reply_id_mode) == 2 && motor->id % 2u != 0u)) {
            frame.data[0] = 0x10u | motor->id;
        }
        frame.data[1] = p >> 8;
        frame.data[2] = p;
        frame.data[3] = v >> 4;
        frame.data[4] = ((v & 0xfu) << 4) | (t >> 8);
        frame.data[5] = t;
        if ((int)motor->index == atomic_load(&disabled_index) ||
            (special && atomic_load(&disable_count[motor->index]) >= 3)) {
            frame.data[6] = 0x70u; /* FSM AUX, enable bit clear. */
        }
        frame.monotonic_us = monotonic_time_us();
        if ((int)motor->index == atomic_load(&old_reply_index))
            frame.monotonic_us -= 200000u;
        frame.time_us = time_us();
        if (special && atomic_load(&disable_faults)) {
            switch (motor->index) {
            case 15: continue; /* Only the shutdown zero torque frame has a reply. */
            case 16: frame.monotonic_us -= 200000u; break;
            case 17: frame.bus += 1u; break;
            case 18: frame.data[6] = 0x70u; frame.data[7] = 0x10u; break;
            case 19: return -1;
            case 20: frame.can_id = 0x7f0u | motor->id; break;
            case 21: /* Duplicates in only one legacy round must not suffice. */
                if (atomic_load(&disable_count[21]) != 2) continue;
                frame_ring_push(&fake_state->frames, &frame);
                break;
            }
        }
        if (special && !atomic_load(&disable_faults)) {
            canfd_packet response = {0};
            response.bus = frame.bus;
            response.frame.can_id = frame.can_id;
            response.frame.len = frame.len;
            memcpy(response.frame.data, frame.data, frame.len);
            CHECK(can_rx_callback(fake_state, &response) == 0);
        } else {
            frame_ring_push(&fake_state->frames, &frame);
        }
    }
    return 0;
}

static flash_state *fixture(void)
{
    flash_state *state = calloc(1u, sizeof(*state));

    CHECK(state != NULL);
    rx_ring_init(&state->rx);
    CHECK(frame_ring_init(&state->frames) == 0);
    CHECK(console_reload_config(state, "config/motor_console.yaml") == 0);
    state->motor_power_on = true;
    state->show_can_output = false;
    state->show_motor_input = false;
    for (size_t i = 0u; i < state->config.entry_count; i++) {
        state->motors[i].online = true;
        state->motors[i].enabled = true;
        state->motors[i].mit_aux_enabled = true;
    }
    for (size_t i = 0u; i < MOTOR_MAP_MAX; i++) {
        atomic_store(&tx_count[i], 0);
        atomic_store(&disable_count[i], 0);
    }
    atomic_store(&drop_index, -1);
    atomic_store(&fail_index, -1);
    atomic_store(&disabled_index, -1);
    atomic_store(&old_reply_index, -1);
    atomic_store(&disable_faults, false);
    atomic_store(&shoulder_millirad, 0);
    atomic_store(&reply_id_mode, 2);
    stop_requested = 0;
    fake_state = state;
    return state;
}

static void destroy_fixture(flash_state *state)
{
    console_joint_destroy(state);
    pthread_mutex_destroy(&state->rx.lock);
    pthread_cond_destroy(&state->rx.cond);
    pthread_mutex_destroy(&state->frames.lock);
    pthread_cond_destroy(&state->frames.cond);
    free(state);
    fake_state = NULL;
    stop_requested = 0;
}

static void write_group(char *path, size_t count, bool duplicate)
{
    int fd = mkstemp(path);
    FILE *output;

    CHECK(fd >= 0);
    output = fdopen(fd, "w");
    CHECK(output != NULL);
    fputs("group,index,position_min_rad,position_max_rad,velocity_max_rad_s,acceleration_max_rad_s2,tracking_error_max_rad\n", output);
    for (size_t i = 0u; i < count; i++) {
        fprintf(output, "test,%zu,-1,1,0.5,1,0.35\n", duplicate ? 15u : 15u + i);
    }
    CHECK(fclose(output) == 0);
}

static joint_group_phase phase_of(flash_state *state)
{
    joint_group_phase phase;

    pthread_mutex_lock(&state->joint_group->lock);
    phase = state->joint_group->phase;
    pthread_mutex_unlock(&state->joint_group->lock);
    return phase;
}

static void wait_phase(flash_state *state, joint_group_phase wanted)
{
    uint64_t deadline = monotonic_time_us() + 2000000u;

    while (monotonic_time_us() < deadline) {
        if (phase_of(state) == wanted) {
            return;
        }
        CHECK(phase_of(state) != JOINT_GROUP_FAILED || wanted == JOINT_GROUP_FAILED);
        usleep(1000u);
    }
    CHECK(!"timed out waiting for group phase");
}

static void test_variable_count(size_t count, int id_mode)
{
    flash_state *state = fixture();
    char path[] = "/tmp/joint-group-XXXXXX";
    double *delta = calloc(count, sizeof(*delta));
    unsigned int old_bus = state->bus;
    unsigned int old_id = state->boot_id;

    CHECK(delta != NULL);
    atomic_store(&reply_id_mode, id_mode);
    write_group(path, count, false);
    delta[count - 1u] = 0.00001;
    CHECK(console_joint_submit(state, path, "test", count, delta, 100u, true) == 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    usleep(10000u);
    pthread_mutex_lock(&state->joint_group->lock);
    CHECK(state->joint_group->rt_status.ready);
    CHECK(state->joint_group->timing_max.wake_late_us >= state->joint_group->timing.wake_late_us);
    CHECK(state->joint_group->timing_max.compute_us >= state->joint_group->timing.compute_us);
    CHECK(state->joint_group->timing_max.send_us >= state->joint_group->timing.send_us);
    pthread_mutex_unlock(&state->joint_group->lock);
    for (size_t i = 0u; i < count; i++) {
        CHECK(atomic_load(&tx_count[15u + i]) > 3);
    }
    CHECK(state->bus == old_bus && state->boot_id == old_id);
    CHECK(atomic_load(&tx_count[0]) == 0 && atomic_load(&tx_count[14]) == 0);
    /* An invalid replan must keep the old holding target/plan unchanged. */
    delta[0] = 100.0;
    CHECK(console_joint_submit(state, path, "test", count, delta, 100u, true) == 0);
    usleep(10000u);
    CHECK(phase_of(state) == JOINT_GROUP_HOLDING && console_joint_active(state));
    pthread_mutex_lock(&state->joint_group->lock);
    CHECK(fabs(state->joint_group->status[0].target - 0.1) < 0.001);
    pthread_mutex_unlock(&state->joint_group->lock);
    /* The same execution entry accepts absolute targets (future IK caller). */
    for (size_t i = 0u; i < count; i++) {
        delta[i] = 0.10001;
    }
    CHECK(console_joint_submit(state, path, "test", count, delta, 100u, false) == 0);
    usleep(150000u);
    CHECK(phase_of(state) == JOINT_GROUP_HOLDING);
    pthread_mutex_lock(&state->joint_group->lock);
    CHECK(fabs(state->joint_group->status[0].target - 0.10001) < 1e-12);
    pthread_mutex_unlock(&state->joint_group->lock);
    console_joint_stop(state);
    CHECK(phase_of(state) == JOINT_GROUP_STOPPED);
    for (size_t i = 0u; i < count; i++) {
        CHECK(atomic_load(&disable_count[15u + i]) >= 3);
        CHECK(!motor_may_be_enabled(&state->motors[state->joint_group->members[i].slot]));
    }
    CHECK(atomic_load(&disable_count[14]) == 0);
    destroy_fixture(state);
    CHECK(unlink(path) == 0);
    free(delta);
}

static void test_reply_id_formats(void)
{
    rx_can_frame frame = {0};

    CHECK(!mit_reply_frame_matches(NULL, 1u));
    CHECK(!mit_reply_identifier_matches(0u, 0u));
    CHECK(!mit_reply_identifier_matches(0x20u, 0x10u));
    frame.len = 8u;
    for (unsigned int id = 1u; id <= 7u; id++) {
        frame.can_id = 0x10u | id;
        frame.data[0] = id;
        CHECK(mit_reply_frame_matches(&frame, id));
        frame.data[0] = 0x10u | id;
        CHECK(mit_reply_frame_matches(&frame, id));
        frame.data[0] = 0x20u | id;
        CHECK(!mit_reply_frame_matches(&frame, id));
        frame.data[0] = 0xffu;
        CHECK(!mit_reply_frame_matches(&frame, id));
        frame.data[0] = 0x10u | id;
        CHECK(!mit_reply_frame_matches(&frame, id == 7u ? 1u : id + 1u));
        frame.len = 7u;
        CHECK(!mit_reply_frame_matches(&frame, id));
        frame.len = 8u;
        frame.can_id = 0x170u | id; /* Register reply, not MIT. */
        CHECK(!mit_reply_frame_matches(&frame, id));
        frame.can_id = 0x7f0u | id; /* Boot reply, not MIT. */
        CHECK(!mit_reply_frame_matches(&frame, id));
    }
}

static void test_captured_replies(void)
{
    flash_state *state = fixture();
    joint_group_control *group;
    FILE *input = fopen("tests/fixtures/elf3_46_left_arm_mit.csv", "r");
    char line[256];
    size_t replayed = 0u;
    size_t previously_matched = 0u;
    size_t slot;
    size_t bad_joint;

    CHECK(input != NULL);
    for (size_t i = 0u; i < state->config.entry_count; i++) {
        state->motors[i].mit_aux_enabled = false;
        state->motors[i].online = false;
    }
    group = console_joint_load_group(state, "config/joint_groups.csv", "left_arm");
    CHECK(group != NULL);
    while (fgets(line, sizeof(line), input) != NULL) {
        unsigned int index, bus, can_id;
        char payload[17];
        canfd_packet packet = {0};
        const motor_map_entry *motor;
        const motor_runtime *runtime;

        if (line[0] == '#') {
            continue;
        }
        CHECK(sscanf(line, "%u,%u,%x,%16s", &index, &bus, &can_id, payload) == 4);
        CHECK(strlen(payload) == 16u);
        motor = console_motor_by_index(state, index, &slot);
        CHECK(motor != NULL && motor->bus == bus);
        packet.bus = bus;
        packet.frame.can_id = can_id;
        packet.frame.len = 8u;
        packet.frame.flags = 0x05u;
        for (size_t byte = 0u; byte < 8u; byte++) {
            unsigned int value;
            CHECK(sscanf(payload + byte * 2u, "%2x", &value) == 1);
            packet.frame.data[byte] = value;
        }
        previously_matched += can_id == (0x10u | motor->id) &&
                              packet.frame.data[0] == motor->id;
        CHECK(can_rx_callback(state, &packet) == 0);
        runtime = &state->motors[slot];
        CHECK(runtime->online && runtime->rx_count == 1u);
        CHECK(strcmp(motor_runtime_state(runtime), "motor") == 0);
        CHECK(fabs(runtime->last_reply.velocity) < 0.02);
        CHECK(fabs(runtime->last_reply.torque) < 0.05);
        CHECK(runtime->last_reply.mos_temperature > 20.0f);
        replayed++;
    }
    CHECK(fclose(input) == 0);
    CHECK(replayed == group->count && previously_matched == 0u);
    CHECK(console_joint_collect(group, 1u) == 0);
    CHECK(console_joint_fresh(group, monotonic_time_us()));
    for (size_t i = 0u; i < group->count; i++) {
        CHECK(group->members[i].feedback_us != 0u);
        group->start[i] = group->members[i].reply.position;
        group->target[i] = group->start[i];
    }
    CHECK(console_motor_by_index(state, 18u, &slot) != NULL);
    CHECK(fabs(state->motors[slot].last_reply.position - 1.56424048) < 1e-5);
    /* Replay the posted request against the actual captured posture. */
    for (size_t i = 0u; i < group->count; i++) {
        if (group->members[i].motor.index == 18u) {
            group->target[i] += 1.5;
            CHECK(joint_trajectory_init(&group->trajectory, group->count, group->start,
                                        group->target, 15.0, group->limits, &bad_joint) != 0);
            CHECK(bad_joint == i);
            group->target[i] = group->start[i] + 0.02;
        }
    }
    CHECK(joint_trajectory_init(&group->trajectory, group->count, group->start,
                                group->target, 4.0, group->limits, &bad_joint) == 0);
    for (size_t i = 0u; i < MOTOR_MAP_MAX; i++) {
        CHECK(atomic_load(&tx_count[i]) == 0 && atomic_load(&disable_count[i]) == 0);
    }
    printf("capture replay: old matcher accepted %zu/%zu; fixed matcher/cache/group accepted %zu/%zu; no TX\n",
           previously_matched, replayed, replayed, replayed);
    console_joint_free(group);
    destroy_fixture(state);
}

static void test_fault(int kind)
{
    flash_state *state = fixture();
    char path[] = "/tmp/joint-fault-XXXXXX";
    double delta[3] = {0};

    write_group(path, 3u, false);
    CHECK(console_joint_submit(state, path, "test", 3u, delta, 50u, true) == 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    if (kind == 0) {
        atomic_store(&drop_index, 16);
    } else if (kind == 1) {
        atomic_store(&fail_index, 16);
    } else if (kind == 2) {
        atomic_store(&disabled_index, 16);
    } else {
        stop_requested = 1;
    }
    if (kind < 3) {
        wait_phase(state, JOINT_GROUP_FAILED);
    } else {
        wait_phase(state, JOINT_GROUP_STOPPED);
    }
    console_joint_stop(state);
    for (unsigned int i = 15u; i < 18u; i++) {
        CHECK(atomic_load(&disable_count[i]) >= 1);
    }
    if (kind == 0) {
        CHECK(strcmp(state->joint_group->reason, "feedback_timeout") == 0);
    }
    destroy_fixture(state);
    CHECK(unlink(path) == 0);
}

static void test_preflight(void)
{
    flash_state *state = fixture();
    char path[] = "/tmp/joint-preflight-XXXXXX";
    double delta[] = {0.0, 0.0};
    size_t slot;

    write_group(path, 2u, false);
    CHECK(console_joint_submit(state, path, "test", 1u, delta, 50u, true) != 0);
    CHECK(console_joint_submit(state, path, "test", 2u, delta, 0u, true) != 0);
    delta[1] = NAN;
    CHECK(console_joint_submit(state, path, "test", 2u, delta, 50u, true) != 0);
    delta[1] = 0.0;
    CHECK(console_motor_by_index(state, 16u, &slot) != NULL);
    state->motors[slot].enabled = false;
    CHECK(console_joint_submit(state, path, "test", 2u, delta, 50u, true) != 0);
    for (size_t i = 0u; i < MOTOR_MAP_MAX; i++) {
        CHECK(atomic_load(&tx_count[i]) == 0 && atomic_load(&disable_count[i]) == 0);
    }
    destroy_fixture(state);
    CHECK(unlink(path) == 0);
    {
        char duplicate_path[] = "/tmp/joint-duplicate-XXXXXX";
        state = fixture();
        write_group(duplicate_path, 2u, true);
        CHECK(console_joint_load_group(state, duplicate_path, "test") == NULL);
        destroy_fixture(state);
        CHECK(unlink(duplicate_path) == 0);
    }
}

static void test_cycle_execution(size_t count, bool from_holding)
{
    flash_state *state = fixture();
    char path[] = "/tmp/joint-cycle-XXXXXX";
    double *delta = calloc(count, sizeof(*delta));
    console_joint_cycle_request request = {(unsigned int)(15u + count - 1u), 0.1, 0.10001};
    uint64_t deadline;

    CHECK(delta != NULL);
    write_group(path, count, false);
    if (from_holding) {
        CHECK(console_joint_submit(state, path, "test", count, delta, 30u, true) == 0);
        wait_phase(state, JOINT_GROUP_HOLDING);
    }
    CHECK(console_joint_submit_request(state, path, "test", 0u, NULL, 50u, false, &request) == 0);
    deadline = monotonic_time_us() + 2000000u;
    for (;;) {
        bool cycling;
        pthread_mutex_lock(&state->joint_group->lock);
        cycling = state->joint_group->cycling;
        pthread_mutex_unlock(&state->joint_group->lock);
        if (cycling) {
            break;
        }
        CHECK(monotonic_time_us() < deadline && phase_of(state) != JOINT_GROUP_FAILED);
        usleep(1000u);
    }
    usleep(220000u);
    CHECK(phase_of(state) == JOINT_GROUP_MOVING);
    pthread_mutex_lock(&state->joint_group->lock);
    CHECK(state->joint_group->cycle_info.completed_cycles >= 1u);
    for (size_t i = 0u; i < count; i++) {
        const joint_group_status *s = &state->joint_group->status[i];
        if (i == count - 1u) {
            CHECK(s->target >= request.first - 1e-10 && s->target <= request.second + 1e-10);
            CHECK((s->start_position == request.first && s->goal_position == request.second) ||
                  (s->start_position == request.second && s->goal_position == request.first));
        } else {
            CHECK(s->target == state->joint_group->start[i]);
            CHECK(s->trajectory_velocity == 0.0 && s->trajectory_acceleration == 0.0);
        }
    }
    pthread_mutex_unlock(&state->joint_group->lock);
    CHECK(console_joint_submit(state, path, "test", count, delta, 100u, true) != 0);
    if (from_holding && count == 3u) {
        atomic_store(&drop_index, 16);
        wait_phase(state, JOINT_GROUP_FAILED);
    }
    console_joint_stop(state);
    for (size_t i = 0u; i < count; i++) {
        CHECK(atomic_load(&disable_count[15u + i]) >= 1);
    }
    CHECK(atomic_load(&tx_count[14]) == 0 && atomic_load(&disable_count[14]) == 0);
    destroy_fixture(state);
    CHECK(unlink(path) == 0);
    free(delta);
}

static void test_cycle_preflight(void)
{
    flash_state *state = fixture();
    char path[] = "/tmp/joint-cycle-reject-XXXXXX";
    console_joint_cycle_request request = {18u, -0.5, 1.5};
    char *bad_command[] = {"joint_cycle", "left_arm", "18", "-0.5", "1.5"};

    write_group(path, 3u, false);
    CHECK(console_joint_cycle_command(state, 5, bad_command) != 0);
    CHECK(console_joint_submit_request(state, path, "test", 0u, NULL, 100u, false, &request) != 0);
    request.index = 15u;
    request.second = request.first;
    CHECK(console_joint_submit_request(state, path, "test", 0u, NULL, 100u, false, &request) != 0);
    for (size_t i = 0u; i < MOTOR_MAP_MAX; i++) {
        CHECK(atomic_load(&tx_count[i]) == 0 && atomic_load(&disable_count[i]) == 0);
    }
    destroy_fixture(state);
    CHECK(unlink(path) == 0);
}

static void write_fourier_profile(const char *path, unsigned int first, unsigned int last, bool invalid)
{
    FILE *file = fopen(path, "w");
    CHECK(file != NULL);
    fputs("index,offset_rad,a1_rad,b1_rad,a2_rad,b2_rad\n", file);
    /* Two rows with different phases; all other members must hold. */
    fprintf(file, "%u,0.1,%g,-0.000002,0.0000005,0.000001\n", first, invalid ? 100.0 : 0.000001);
    if (last != first) fprintf(file, "%u,0.1,-0.000002,0.000001,0,0.0000005\n", last);
    CHECK(fclose(file) == 0);
}

static void wait_fourier(flash_state *state, uint64_t periods)
{
    uint64_t deadline = monotonic_time_us() + 2000000u;
    for (;;) {
        bool ready;
        pthread_mutex_lock(&state->joint_group->lock);
        ready = state->joint_group->fourier_active &&
                state->joint_group->fourier_info.completed_periods >= periods;
        pthread_mutex_unlock(&state->joint_group->lock);
        if (ready) return;
        CHECK(monotonic_time_us() < deadline && phase_of(state) != JOINT_GROUP_FAILED);
        usleep(1000u);
    }
}

static void test_fourier_execution(size_t count, bool from_holding, bool finite)
{
    flash_state *state = fixture();
    char path[] = "/tmp/joint-fourier-group-XXXXXX";
    char coefficients[] = "/tmp/joint-fourier-profile-XXXXXX";
    int fd = mkstemp(coefficients);
    double *delta = calloc(count, sizeof(*delta));
    console_joint_fourier_request request = {coefficients, 40u, finite ? 2u : 0u};

    CHECK(fd >= 0 && close(fd) == 0 && delta != NULL);
    write_group(path, count, false);
    write_fourier_profile(coefficients, 15u, 15u + count - 1u, false);
    if (from_holding) {
        CHECK(console_joint_submit(state, path, "test", count, delta, 20u, true) == 0);
        wait_phase(state, JOINT_GROUP_HOLDING);
    }
    CHECK(console_joint_submit_extended(state, path, "test", 0, NULL, 50u, false, NULL, &request) == 0);
    wait_fourier(state, 1u);
    CHECK(console_joint_submit(state, path, "test", count, delta, 20u, true) != 0);
    if (finite) {
        wait_phase(state, JOINT_GROUP_HOLDING);
        pthread_mutex_lock(&state->joint_group->lock);
        CHECK(state->joint_group->fourier_info.stage == JOINT_FOURIER_HOLD);
        for (size_t i = 0u; i < count; i++) {
            joint_group_status *s = &state->joint_group->status[i];
            CHECK(s->trajectory_velocity == 0.0 && s->trajectory_acceleration == 0.0);
            if (i > 0u && i + 1u < count) CHECK(s->target == state->joint_group->start[i]);
        }
        double previous_target = state->joint_group->status[0].target;
        double *previous_coefficients = state->joint_group->active_profile.sine;
        pthread_mutex_unlock(&state->joint_group->lock);
        /* Rejected Fourier replans retain the previous plan and ownership. */
        write_fourier_profile(coefficients, 15u, 15u + count - 1u, true);
        CHECK(console_joint_submit_extended(state, path, "test", 0, NULL, 50u, false, NULL, &request) == 0);
        usleep(10000u);
        pthread_mutex_lock(&state->joint_group->lock);
        CHECK(state->joint_group->phase == JOINT_GROUP_HOLDING);
        CHECK(state->joint_group->status[0].target == previous_target);
        CHECK(state->joint_group->active_profile.sine == previous_coefficients);
        pthread_mutex_unlock(&state->joint_group->lock);
        if (count == 3u && from_holding) console_joint_status(state);
        /* Back to an existing point request without restarting the worker. */
        CHECK(console_joint_submit(state, path, "test", count, delta, 20u, true) == 0);
        usleep(50000u);
        CHECK(phase_of(state) == JOINT_GROUP_HOLDING);
        pthread_mutex_lock(&state->joint_group->lock);
        CHECK(!state->joint_group->fourier_active && state->joint_group->active_profile.sine == NULL);
        pthread_mutex_unlock(&state->joint_group->lock);
    } else {
        CHECK(phase_of(state) == JOINT_GROUP_MOVING);
        if (count == 3u && from_holding) {
            atomic_store(&drop_index, 16);
            wait_phase(state, JOINT_GROUP_FAILED);
        }
    }
    console_joint_stop(state);
    for (size_t i = 0u; i < count; i++) CHECK(atomic_load(&disable_count[15u+i]) >= 1);
    CHECK(atomic_load(&tx_count[14]) == 0 && atomic_load(&disable_count[14]) == 0);
    destroy_fixture(state);
    CHECK(unlink(path) == 0 && unlink(coefficients) == 0);
    free(delta);
}

static void test_fourier_preflight(void)
{
    flash_state *state = fixture();
    char path[] = "/tmp/joint-fourier-preflight-XXXXXX";
    char coefficients[] = "/tmp/joint-fourier-invalid-XXXXXX";
    int fd = mkstemp(coefficients);
    console_joint_fourier_request request = {coefficients, 40u, 1u};
    char *bad_command[] = {"joint_fourier", "left_arm", "0", "50", "1", coefficients};

    CHECK(fd >= 0 && close(fd) == 0);
    write_group(path, 3, false);
    write_fourier_profile(coefficients, 18u, 18u, false); /* Outside selected group. */
    CHECK(console_joint_submit_extended(state, path, "test", 0, NULL, 50, false, NULL, &request) != 0);
    CHECK(console_joint_fourier_command(state, 6, bad_command) != 0);
    CHECK(console_joint_fourier_command(state, 5, bad_command) != 0);
    request.period_ms = 0;
    CHECK(console_joint_submit_extended(state, path, "test", 0, NULL, 50, false, NULL, &request) != 0);
    for (size_t i = 0u; i < MOTOR_MAP_MAX; i++) {
        CHECK(atomic_load(&tx_count[i]) == 0 && atomic_load(&disable_count[i]) == 0);
    }
    /* Exercise the interactive Fourier entry with the actual configured group. */
    write_fourier_profile(coefficients, 18u, 18u, false);
    char *valid_command[] = {"joint_fourier", "left_arm", "40", "50", "2", coefficients};
    CHECK(console_run_command(state, 6, valid_command) == 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    CHECK(state->joint_group->count == 7u);
    console_joint_stop(state);
    destroy_fixture(state);
    CHECK(unlink(path) == 0 && unlink(coefficients) == 0);
}

static void test_command_usage(void)
{
    flash_state *state = fixture();
    char *cases[][8] = {
        {"joint_move"},
        {"joint_move", "left_arm", "0", "0"},
        {"joint_move", "left_arm", "600001", "0"},
        {"joint_move", "left_arm", "1000", "invalid"},
        {"joint_move", "left_arm", "1000", "nan"},
        {"joint_move", "left_arm", "1000", "0"}, /* Wrong group size. */
        {"joint_cycle"},
        {"joint_cycle", "left_arm", "18", "0", "1", "0"},
        {"joint_cycle", "left_arm", "18", "0", "0", "1000"},
        {"joint_cycle", "left_arm", "invalid", "0", "1", "1000"},
        {"joint_cycle", "left_arm", "18", "nan", "1", "1000"},
        {"joint_cycle", "left_arm", "00", "0", "1", "1000"}, /* Not a member. */
        {"joint_status", "extra"},
        {"joint_stop", "extra"},
        {"joint_fourier"},
        {"joint_fourier", "left_arm", "0", "1000", "1", "unused.csv"},
        {"joint_fourier", "left_arm", "1000", "0", "1", "unused.csv"},
        {"joint_fourier", "left_arm", "1000", "1000", "invalid", "unused.csv"},
    };

    for (size_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); i++) {
        FILE *capture = tmpfile();
        char output[4096];
        char expected[128];
        int argc = 0;
        int saved_stdout;
        size_t bytes;

        CHECK(capture != NULL);
        while (cases[i][argc] != NULL) argc++;
        CHECK(fflush(stdout) == 0);
        saved_stdout = dup(STDOUT_FILENO);
        CHECK(saved_stdout >= 0 && dup2(fileno(capture), STDOUT_FILENO) >= 0);
        CHECK(console_run_command(state, argc, cases[i]) != 0);
        CHECK(fflush(stdout) == 0 && dup2(saved_stdout, STDOUT_FILENO) >= 0);
        CHECK(close(saved_stdout) == 0);
        rewind(capture);
        bytes = fread(output, 1u, sizeof(output) - 1u, capture);
        output[bytes] = '\0';
        snprintf(expected, sizeof(expected), "usage: %s", cases[i][0]);
        CHECK(strstr(output, expected) != NULL);
        CHECK(fclose(capture) == 0);
    }
    for (size_t i = 0u; i < MOTOR_MAP_MAX; i++) {
        CHECK(atomic_load(&tx_count[i]) == 0 && atomic_load(&disable_count[i]) == 0);
    }
    destroy_fixture(state);
}

static void test_group_recording(size_t count)
{
    flash_state *state = fixture();
    char config[] = "/tmp/group-recording-config-XXXXXX";
    char directory[] = "/tmp/group-recording-XXXXXX";
    double *delta = calloc(count, sizeof(*delta));
    unsigned int *indices = calloc(count, sizeof(*indices));
    const char *path;
    joint_feedback_result result;

    CHECK(delta && indices && mkdtemp(directory));
    write_group(config, count, false);
    for (size_t i = 0; i < count; i++) indices[i] = 15u+i;
    CHECK(joint_feedback_csv_start(directory, "test", count, indices, &path) == 0);
    CHECK(joint_feedback_csv_start(directory, "test", count, indices, &path) != 0);
    CHECK(console_joint_submit(state, config, "test", count, delta, 30u, true) == 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    usleep(count == 1u ? 300000 : 10000);
    atomic_store(&drop_index, 15);
    wait_phase(state, JOINT_GROUP_FAILED);
    console_joint_stop(state);
    CHECK(joint_feedback_csv_stop(&result) == 1);
    CHECK(!joint_feedback_csv_active() && result.frames > 5 && result.rows == result.frames * count);
    FILE *input = fopen(result.path, "r");
    CHECK(input != NULL);
    char line[4096];
    CHECK(fgets(line, sizeof(line), input));
    CHECK(strstr(line, ",trajectory_acc_rad_s2,") && !strstr(line, ",acceleration_rad_s2,"));
    CHECK(strstr(line, ",wake_late_us,compute_us,send_us,control_velocity_rad_s,"));
    CHECK(strstr(line, ",hold_zero_velocity,hold_integral_frozen,pid_torque_nm,"));
    CHECK(strstr(line, ",gravity_torque_nm,force_torque_nm,torque_unclamped_nm,integral_limited\n"));
    size_t rows = 0, invalid_rows = 0, corrected_rows = 0;
    while (fgets(line, sizeof(line), input)) {
        char *cursor = line;
        char *columns[48];
        for (size_t i = 0; i < 48; i++) {
            columns[i] = strsep(&cursor, ",");
            CHECK(columns[i] != NULL);
        }
        CHECK(cursor == NULL);
        CHECK(strtoul(columns[1], NULL, 10) == indices[rows % count]);
        CHECK(strtoull(columns[0], NULL, 10) <= strtoull(columns[4], NULL, 10));
        CHECK(isfinite(strtod(columns[40], NULL)));
        CHECK(strtoul(columns[41], NULL, 10) <= 1u);
        CHECK(strtoul(columns[42], NULL, 10) <= 1u);
        if (!strcmp(columns[41], "1")) {
            CHECK(strtod(columns[40], NULL) == 0.0);
            CHECK(fabs(strtod(columns[13], NULL)) > 0.0); /* Raw quantized value remains. */
            corrected_rows++;
        }
        CHECK(fabs(strtod(columns[21], NULL)) <= strtod(columns[23], NULL) + 1e-5);
        if (!strcmp(columns[34], "0")) {
            invalid_rows++;
            CHECK(!strcmp(columns[35], "feedback_timeout"));
        }
        rows++;
    }
    CHECK(fclose(input) == 0 && rows == result.rows);
    if (count == 1u) CHECK(corrected_rows > 5u);
    CHECK(invalid_rows == count || (invalid_rows == 0 && result.dropped_frames > 0));
    CHECK(unlink(result.path) == 0 && rmdir(directory) == 0 && unlink(config) == 0);
    destroy_fixture(state);
    free(delta); free(indices);
}

static void test_group_recording_commands(void)
{
    flash_state *state = fixture();
    char *start[] = {"feedback_start", "left_arm"};
    char *single[] = {"feedback_start", "18"};
    char *stop[] = {"feedback_stop"};
    char *move[] = {"joint_move", "left_arm", "30", "0", "0", "0", "0", "0", "0", "0"};
    CHECK(console_run_command(state, 2, start) == 0);
    CHECK(console_run_command(state, 2, single) != 0);
    CHECK(console_run_command(state, 10, move) == 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    CHECK(console_run_command(state, 1, stop) == 0);
    CHECK(console_joint_active(state));
    CHECK(console_run_command(state, 2, start) == 0);
    usleep(10000);
    CHECK(console_run_command(state, 1, stop) == 0);
    CHECK(console_joint_active(state));
    console_joint_stop(state);
    CHECK(console_run_command(state, 2, single) == 0);
    CHECK(console_run_command(state, 2, start) != 0);
    CHECK(console_run_command(state, 1, stop) == 0);
    destroy_fixture(state);
}

static void test_rt_rejection_sends_nothing(void)
{
    flash_state *state = fixture();
    char path[] = "/tmp/joint-rt-reject-XXXXXX";
    double delta[3] = {0};
    write_group(path, 3, false);
    setenv("BXI_HW_CONTROL_CPU", "bad", 1);
    CHECK(console_joint_submit(state, path, "test", 3, delta, 50, true) != 0);
    unsetenv("BXI_HW_CONTROL_CPU");
    setenv("BXI_HW_CONTROL_RT_PRIO", "10", 1);
    CHECK(console_joint_submit(state, path, "test", 3, delta, 50, true) != 0);
    unsetenv("BXI_HW_CONTROL_RT_PRIO");
    for (size_t i = 0; i < MOTOR_MAP_MAX; i++) {
        CHECK(atomic_load(&tx_count[i]) == 0 && atomic_load(&disable_count[i]) == 0);
    }
    destroy_fixture(state);
    CHECK(unlink(path) == 0);
}

static void test_scale_teach(void)
{
    flash_state *state = fixture();
    char *teach[] = {"joint_scale_teach", "left_arm", "10"};
    char *approach[] = {"joint_scale_approach", "left_arm"};
    test_scale_frames = true;
    for (size_t i = 0; i < state->config.entry_count; i++) {
        motor_runtime *r = &state->motors[i];
        r->enabled = false;
        r->last_reply_us = time_us() - 200000u;
        r->last_reply.motor_id = state->config.entries[i].id;
        r->last_reply.position = -0.2f;
        r->mit_aux_enabled = false;
    }
    size_t last;
    CHECK(console_motor_by_index(state, 21u, &last) != NULL);
    state->motors[last].enabled = true;
    CHECK(console_run_command(state, 3, teach) != 0);
    for (size_t i = 0; i < MOTOR_MAP_MAX; ++i) CHECK(atomic_load(&tx_count[i]) == 0);
    state->motors[last].enabled = false;
    CHECK(console_run_command(state, 3, teach) == 0);
    CHECK(g_scale_teach.valid && fabs(g_scale_teach.lift_m - 0.010) < 1e-12);
    for (size_t i = 0; i < MOTOR_MAP_MAX; ++i) {
        CHECK(atomic_load(&disable_count[i]) == 0);
        CHECK(atomic_load(&tx_count[i]) == (i >= 15 && i <= 21));
        if (i >= 15 && i <= 21) CHECK(fabs(g_scale_teach.q_contact[i] - 0.1) < 0.001);
    }
    CHECK(state->joint_group == NULL);
    atomic_store(&drop_index, 15);
    CHECK(console_run_command(state, 3, teach) != 0 && !g_scale_teach.valid);
    CHECK(console_run_command(state, 2, approach) != 0);
    atomic_store(&drop_index, -1);
    atomic_store(&old_reply_index, 18);
    CHECK(console_run_command(state, 3, teach) != 0 && !g_scale_teach.valid);
    atomic_store(&old_reply_index, -1);
    atomic_store(&fail_index, 17);
    CHECK(console_run_command(state, 3, teach) != 0 && !g_scale_teach.valid);
    atomic_store(&fail_index, -1);
    state->motors[last].mit_aux_enabled = true;
    atomic_store(&disabled_index, 21);
    CHECK(console_run_command(state, 2, teach) == 0);
    CHECK(fabs(g_scale_teach.lift_m - 0.030) < 1e-12);
    g_scale_teach.valid = false;
    test_scale_frames = false;
    destroy_fixture(state);
}

static void test_disable_confirmation(void)
{
    flash_state *state = fixture();
    char *stop[] = {"joint_stop"};
    char *teach[] = {"joint_scale_teach", "left_arm", "10"};
    double delta[7] = {0};
    for (unsigned int i = 15; i <= 21; ++i) {
        size_t slot;
        CHECK(console_motor_by_index(state, i, &slot));
        state->motors[slot].mit_aux_enabled = i == 18;
    }
    CHECK(console_joint_submit(state, "config/joint_groups.csv", "left_arm", 7,
                               delta, 30, true) == 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    atomic_store(&disable_faults, true);
    CHECK(console_run_command(state, 1, stop) != 0);
    CHECK(!strcmp(state->joint_group->reason, "disable_unconfirmed"));
    for (size_t i = 0; i < 7; ++i) {
        const motor_runtime *r = &state->motors[state->joint_group->members[i].slot];
        CHECK(r->disable_unconfirmed && motor_may_be_enabled(r) && !motor_ready_for_control(r));
        CHECK(atomic_load(&disable_count[15+i]) >= 3);
    }
    int before = atomic_load(&tx_count[15]);
    CHECK(console_run_command(state, 3, teach) != 0);
    CHECK(console_joint_submit(state, "config/joint_groups.csv", "left_arm", 7,
                               delta, 30, true) != 0);
    CHECK(atomic_load(&tx_count[15]) == before);
    state->config.scan_timeout_ms = 1u;
    char *retry[] = {"mit_disable_single", "15"};
    CHECK(console_run_command(state, 2, retry) != 0);
    size_t slot;
    CHECK(console_motor_by_index(state, 15, &slot));
    CHECK(state->motors[slot].disable_unconfirmed);
    atomic_store(&disable_faults, false);
    CHECK(console_run_command(state, 2, retry) == 0);
    CHECK(!motor_may_be_enabled(&state->motors[slot]));
    retry[1] = "18";
    CHECK(console_run_command(state, 2, retry) == 0);
    CHECK(console_motor_by_index(state, 18, &slot));
    CHECK(!motor_may_be_enabled(&state->motors[slot]));
    destroy_fixture(state);
}

static void wait_scale(flash_state *state, scale_phase phase, double command_n)
{
    joint_group_control *group = state->joint_group;
    uint64_t end = monotonic_time_us() + 4000000u;
    while (monotonic_time_us() < end) {
        pthread_mutex_lock(&group->lock);
        bool ready = group->scale_phase == phase && !group->pending &&
                     fabs(group->scale_command_n - command_n) < 1e-9;
        CHECK(group->phase != JOINT_GROUP_FAILED);
        pthread_mutex_unlock(&group->lock);
        if (ready) return;
        usleep(1000);
    }
    console_joint_status(state);
    CHECK(!"scale phase timeout");
}

static void test_scale_force(void)
{
    flash_state *state = fixture();
    char *teach[] = {"joint_scale_teach", "left_arm", "1"};
    char *approach[] = {"joint_scale_approach", "left_arm", "1000"};
    char *force[] = {"joint_scale_force", "left_arm", "5"};
    char *release[] = {"joint_scale_force_stop"};
    char *stop[] = {"joint_stop"};
    size_t slot;
    for (size_t i = 0; i < state->config.entry_count; ++i) {
        motor_runtime *r = &state->motors[i];
        r->enabled = false;
        r->last_reply_us = time_us();
        r->last_reply.motor_id = state->config.entries[i].id;
        r->last_reply.position = 0.1f;
        r->mit_aux_enabled = false;
    }
    CHECK(console_run_command(state, 3, teach) == 0);
    for (unsigned int i = 15; i <= 21; ++i) {
        CHECK(console_motor_by_index(state, i, &slot));
        state->motors[slot].enabled = true;
    }
    CHECK(console_motor_by_index(state, 14u, &slot));
    state->motors[slot].enabled = true; /* Outside the group. */
    CHECK(console_run_command(state, 3, approach) == 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    joint_group_control *group = state->joint_group;
    CHECK(console_run_command(state, 3, force) == 0);
    wait_scale(state, SCALE_PHASE_CONTACT, 0);
    CHECK(console_run_command(state, 1, release) == 0);
    wait_scale(state, SCALE_PHASE_RETRACT, 0);
    wait_scale(state, SCALE_PHASE_APPROACH, 0);
    wait_phase(state, JOINT_GROUP_HOLDING);

    /* Measured q differs from the taught point. The real worker must never
     * turn this offset or the accumulated approach integral into force. */
    atomic_store(&shoulder_millirad, 5);
    CHECK(console_run_command(state, 3, force) == 0);
    wait_scale(state, SCALE_PHASE_FORCE, 5.0);
    CHECK(console_run_command(state, 3, force) != 0);
    double delta[7] = {0};
    CHECK(console_joint_submit(state, "config/joint_groups.csv", "left_arm", 7,
                               delta, 50, true) != 0);
    usleep(100000);
    joint_group_status sample[7];
    pthread_mutex_lock(&group->lock);
    CHECK(group->scale_phase == SCALE_PHASE_FORCE && group->scale_command_n == 5.0);
    memcpy(sample, group->status, sizeof sample);
    pthread_mutex_unlock(&group->lock);
    CHECK(fabs(sample[0].target - sample[0].reply.position) > 0.003);
    double q[ELF3_MODEL_JOINT_COUNT], gravity[7], jac[ARM_DYNAMICS_TCP_JACOBIAN_DIM];
    memcpy(q, g_scale_teach.q_contact, sizeof q);
    for (size_t i = 0; i < 7; ++i) q[15+i] = sample[i].reply.position;
    char err[256];
    arm_dynamics_t *model = NULL;
    CHECK(!arm_dynamics_create(&model, console_scale_urdf_path(), elf3_model_pinocchio_joints,
                                ELF3_MODEL_JOINT_COUNT, elf3_left_arm_pinocchio_joints,
                                err, sizeof err));
    CHECK(!arm_dynamics_compute_gravity(model, q, ELF3_MODEL_JOINT_COUNT, gravity, err, sizeof err));
    CHECK(!arm_dynamics_compute_tcp_jacobian(model, q, ELF3_MODEL_JOINT_COUNT, jac, err, sizeof err));
    arm_dynamics_destroy(model);
    for (size_t i = 0; i < 7; ++i) {
        double expected = gravity[i] - 5.0 * jac[14+i] - scale_damping[i] * sample[i].reply.velocity;
        CHECK(fabs(sample[i].torque - expected) < 1e-5 && sample[i].target_velocity == 0.0);
        CHECK(!sample[i].hold_zero_velocity && !sample[i].hold_integral_frozen);
        CHECK(sample[i].control_velocity == sample[i].reply.velocity);
    }
    CHECK(console_run_command(state, 1, release) == 0);
    usleep(60000);
    pthread_mutex_lock(&group->lock);
    CHECK(group->scale_phase == SCALE_PHASE_UNLOAD &&
          group->scale_command_n > 0.0 && group->scale_command_n < 5.0);
    pthread_mutex_unlock(&group->lock);
    wait_scale(state, SCALE_PHASE_RETRACT, 0);
    wait_scale(state, SCALE_PHASE_APPROACH, 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    CHECK(console_run_command(state, 3, force) == 0);
    wait_scale(state, SCALE_PHASE_FORCE, 5.0);
    atomic_store(&shoulder_millirad, 100);
    wait_scale(state, SCALE_PHASE_GUARD, 0);
    CHECK(console_run_command(state, 3, force) != 0);
    pthread_mutex_lock(&group->lock);
    CHECK(!strcmp(group->reason, "tcp_below_taught_point"));
    pthread_mutex_unlock(&group->lock);
    CHECK(console_run_command(state, 1, release) == 0);
    wait_scale(state, SCALE_PHASE_RETRACT, 0);
    wait_scale(state, SCALE_PHASE_APPROACH, 0);
    wait_phase(state, JOINT_GROUP_HOLDING);
    CHECK(console_run_command(state, 1, stop) == 0);
    CHECK(group->scale_phase == SCALE_PHASE_NONE && group->scale_command_n == 0.0);
    for (size_t i = 0; i < 7; ++i) {
        CHECK(!motor_may_be_enabled(&state->motors[group->members[i].slot]));
        CHECK(group->status[i].torque == 0.0);
    }
    CHECK(state->motors[slot].enabled && !atomic_load(&disable_count[14]));
    atomic_store(&shoulder_millirad, 0);
    CHECK(console_run_command(state, 3, teach) == 0);
    g_scale_teach.valid = false;
    destroy_fixture(state);
}

static void test_scale_limits_and_rejection(void)
{
    flash_state *state = fixture();
    joint_group_control *group = console_joint_load_group(state, "config/joint_groups.csv", "left_arm");
    CHECK(group);
    double tcp[3] = {0};
    joint_group_member *joint = &group->members[0];
    CHECK(!console_scale_guard(group, tcp));
    /* Lateral drift alone no longer cancels force, even above 15 mm.
     * Vertical travel and speed still trip with the same XY offset. */
    tcp[0] = 0.020;
    tcp[1] = -0.025;
    CHECK(!console_scale_guard(group, tcp));
    tcp[2] = -SCALE_MAX_SINK_M - 0.001;
    CHECK(!strcmp(console_scale_guard(group, tcp), "tcp_below_taught_point"));
    tcp[2] = SCALE_MAX_RISE_M + 0.001;
    CHECK(!strcmp(console_scale_guard(group, tcp), "tcp_above_taught_point"));
    tcp[2] = 0.0;
    tcp[1] = NAN;
    CHECK(!strcmp(console_scale_guard(group, tcp), "invalid_tcp"));
    tcp[1] = 0.0;
    joint->reply.velocity = 0.6;
    CHECK(!strcmp(console_scale_guard(group, tcp), "scale_joint_speed"));
    joint->integral = 8.0;
    CHECK(!console_scale_torque(joint, 0, 1.0, 2.0));
    CHECK(joint->integral == 0.0 && fabs(joint->torque - (3.0 - scale_damping[0]*0.6)) < 1e-5);
    CHECK(console_scale_torque(joint, 0, 1000, 0) != 0);
    CHECK(console_scale_torque(joint, 0, NAN, 0) != 0);
    group->phase = JOINT_GROUP_HOLDING;
    group->scale_phase = SCALE_PHASE_APPROACH;
    group->scale_force_n = 5;
    group->pending = group->scale_force_pending = true;
    CHECK(console_joint_prepare_trajectory(group) == 1);
    CHECK(!group->pending && !group->scale_force_pending && !group->scale_force_n);
    uint64_t start = 1;
    CHECK(!console_scale_step(group, 10000000, &start));
    CHECK(group->scale_phase == SCALE_PHASE_APPROACH);
    group->scale_phase = SCALE_PHASE_FORCE;
    group->scale_ramp_us = start;
    group->scale_force_n = 5;
    CHECK(!console_scale_step(group, start + 3600000000ULL, &start));
    CHECK(group->scale_command_n == 5.0 && group->scale_phase == SCALE_PHASE_FORCE);
    group->scale_stop_requested = true;
    CHECK(!console_scale_step(group, 3600000100ULL, &start));
    CHECK(group->scale_phase == SCALE_PHASE_UNLOAD);
    CHECK(!console_scale_step(group, 3600000100ULL + SCALE_UNLOAD_US, &start));
    CHECK(group->scale_phase == SCALE_PHASE_BRAKE && group->scale_command_n == 0.0);
    joint->reply.velocity = 0.0;
    CHECK(!console_scale_step(group, start + 1000u, &start));
    CHECK(group->scale_phase == SCALE_PHASE_RETRACT);
    console_joint_free(group);
    destroy_fixture(state);
}

static void test_holding_pid_and_total_limit(void)
{
    flash_state *state = fixture();
    joint_group_control *group = console_joint_load_group(state, "config/joint_groups.csv", "left_arm");
    CHECK(group != NULL);
    joint_group_member *joint = &group->members[0];
    joint->reply = (bxi_motor_reply){.position=0.0f, .velocity=-0.0109901428f};
    joint->integral = 1.2;
    /* Moving path is exactly the existing shared PID when feedforward is zero. */
    double expected_i=joint->integral, expected_v=0;
    float expected=console_control_torque(&joint->control,&joint->reply,
                         .05,.01,.001,&expected_i,&expected_v);
    joint->feedback_us=1000000u;
    console_joint_position_torque(joint,false,.05,.01,.001,0);
    CHECK(fabs(joint->torque-expected)<1e-6);
    CHECK(joint->integral==expected_i && joint->target_velocity==expected_v);
    CHECK(!joint->hold_filter.zero_velocity);
    double retained=0;
    for (unsigned int ms=0; ms<=1000; ++ms) {
        joint->feedback_us=2000000u+ms*1000u;
        console_joint_position_torque(joint,true,0,0,.001,2.0);
        CHECK(joint->reply.velocity==-0.0109901428f); /* Raw feedback is unchanged. */
        if (ms==200) retained=joint->integral;
        if (ms>=200) {
            CHECK(joint->hold_filter.zero_velocity && joint->hold_filter.integral_frozen);
            CHECK(joint->control_velocity==0.0 && joint->target_velocity==0.0);
            CHECK(joint->integral==retained); /* Retain load support, never zero it. */
            CHECK(fabs(joint->torque-(retained+2.0))<1e-6);
        }
    }
    joint->feedback_us+=1000;
    console_joint_position_torque(joint,false,0,.001,.001,2.0);
    CHECK(!joint->hold_filter.zero_velocity && !joint->hold_filter.integral_frozen);
    CHECK(joint->control_velocity==joint->reply.velocity);

    joint->reply.velocity=0;
    joint->integral=0;
    joint->feedback_us+=1000;
    console_joint_position_torque(joint,false,1.0,0,.01,14.0);
    CHECK(fabs(joint->torque-15.0)<1e-6 && joint->integral_limited);
    CHECK(joint->integral==0); /* Gravity consumes most of the torque budget. */
    joint->integral=2.0;
    joint->feedback_us+=1000;
    console_joint_position_torque(joint,false,-1.0,0,.01,30.0);
    CHECK(fabs(joint->torque-15.0)<1e-6);
    CHECK(joint->integral<2.0 && !joint->integral_limited); /* Allow unwinding. */
    joint->integral=0;
    joint->feedback_us+=1000;
    console_joint_position_torque(joint,false,-1.0,0,.01,-14.0);
    CHECK(fabs(joint->torque+15.0)<1e-6 && joint->integral_limited);
    CHECK(joint->integral==0);
    joint->wire_limits.t_min=-4.0f; joint->wire_limits.t_max=4.0f;
    joint->feedback_us+=1000;
    console_joint_position_torque(joint,false,0,0,.001,6.0);
    CHECK(joint->torque==4.0f); /* The tighter wire limit also remains active. */

    joint->hold_filter.zero_velocity=joint->hold_filter.integral_frozen=true;
    joint->reply.velocity=-0.0109901428f;
    CHECK(console_scale_torque(joint,0,1.0,0.0)==0);
    CHECK(!joint->hold_filter.zero_velocity && !joint->hold_filter.integral_frozen);
    CHECK(joint->integral==0.0 && joint->control_velocity==joint->reply.velocity);
    CHECK(fabs(joint->torque-(1.0-scale_damping[0]*joint->reply.velocity))<1e-6);
    console_joint_free(group);
    destroy_fixture(state);
}

int main(void)
{
    const size_t counts[] = {1u, 3u, 7u, 11u};
    /* Offline CAN tests always inherit the test runner's ordinary scheduling. */
    unsetenv("BXI_PCI_RX_CPU");
    unsetenv("BXI_HW_CONTROL_CPU");
    unsetenv("BXI_HW_CONTROL_RT_PRIO");
    unsetenv("BXI_HW_MLOCK");
    unsetenv("BXI_PINOCCHIO_GRAVITY");

    test_holding_pid_and_total_limit();
    test_scale_teach();
    test_disable_confirmation();
    test_scale_limits_and_rejection();
    test_scale_force();
    test_reply_id_formats();
    test_captured_replies();
    test_preflight();
    test_rt_rejection_sends_nothing();
    test_cycle_preflight();
    test_fourier_preflight();
    test_command_usage();
    test_group_recording_commands();
    for (int mode = 0; mode < 3; mode++) {
        for (size_t i = 0u; i < sizeof(counts) / sizeof(counts[0]); i++) {
            test_variable_count(counts[i], mode);
        }
    }
    for (int kind = 0; kind < 4; kind++) {
        test_fault(kind);
    }
    for (size_t i = 0u; i < sizeof(counts) / sizeof(counts[0]); i++) {
        test_group_recording(counts[i]);
        test_cycle_execution(counts[i], false);
        test_cycle_execution(counts[i], true);
        test_fourier_execution(counts[i], false, true);
        test_fourier_execution(counts[i], true, true);
        test_fourier_execution(counts[i], false, false);
        test_fourier_execution(counts[i], true, false);
    }
    puts("joint_group: variable counts, hold/replan, relative/absolute, faults and shutdown passed; no hardware");
    return 0;
}
