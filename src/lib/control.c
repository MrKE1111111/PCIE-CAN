/*
 * Power, MIT control, scanning and CAN statistics commands for main.c.
 *
 * Included by main.c; do not add as a standalone CMake source.
 */

static void console_record_timeouts(flash_state *state,
                                    const unsigned int *before,
                                    int selected_slot)
{
    size_t i;

    for (i = 0u; i < state->config.entry_count; i++) {
        const motor_map_entry *m = &state->config.entries[i];

        if (selected_slot >= 0 && i != (size_t)selected_slot) {
            continue;
        }
        if (state->motors[i].rx_count == before[i]) {
            state->motors[i].timeout_count++;
            state->can_stats[m->bus].reply_timeouts++;
            if (state->can_stats[m->bus].outstanding_replies > 0u) {
                state->can_stats[m->bus].outstanding_replies--;
            }
        }
    }
}

static int load_flash_plan_config(const char *path, flash_plan_config *plan);
static const motor_map_entry *console_motor_by_bus_id(flash_state *state,
                                                       unsigned int bus,
                                                       unsigned int id,
                                                       size_t *slot);
static bool console_read_motor_register(flash_state *state,
                                        const motor_map_entry *motor,
                                        uint32_t reg,
                                        uint32_t *value);
static int console_parse_register_value_arg(reg_value_type type,
                                            const char *text,
                                            unsigned int *raw_value);
static int console_parse_register_type_arg(const char *text,
                                           reg_value_type *type);
static size_t console_print_motor_offline_rows(const flash_state *state);
static size_t console_update_online_from_rx_delta(flash_state *state,
                                                  const unsigned int *before);

static bool console_split_joint_axis_name(const char *name,
                                          const char **joint_start,
                                          size_t *joint_name_len,
                                          const char **joint,
                                          const char **axis)
{
    static const struct {
        const char *joint;
        const char *marker;
    } patterns[] = {
        {"pitch", "pitch、"},
        {"roll", "roll、"},
        {"yaw", "yaw、"},
    };
    size_t i;

    if (name == NULL) {
        return false;
    }
    for (i = 0u; i < sizeof(patterns) / sizeof(patterns[0]); i++) {
        const char *p = strstr(name, patterns[i].marker);

        if (p != NULL) {
            *joint_start = name;
            *joint_name_len = (size_t)(p - name);
            *joint = patterns[i].joint;
            *axis = p + strlen(patterns[i].marker);
            return **axis != '\0';
        }
    }
    return false;
}

static void console_print_motor_presence_row(const motor_map_entry *m,
                                             const char *presence)
{
    const char *name = m->name[0] != '\0' ? m->name : "-";
    const char *base = NULL;
    const char *joint = NULL;
    const char *axis = NULL;
    size_t base_len = 0u;

    if (console_split_joint_axis_name(name, &base, &base_len, &joint, &axis)) {
        printf("[motor%02u]: %s name=%.*s joint=%-5s axis=%s bus=%u id=%u\n",
               m->index,
               presence,
               (int)base_len,
               base,
               joint,
               axis,
               m->bus,
               m->id);
    } else {
        printf("[motor%02u]: %s name=%s bus=%u id=%u\n",
               m->index, presence, name, m->bus, m->id);
    }
}

static void console_home_gains_for_motor(const flash_state *state,
                                         const motor_map_entry *motor,
                                         float *kp,
                                         float *kd)
{
    unsigned int index = motor->index;

    *kp = state->config.home_kp;
    *kd = state->config.home_kd;
    if (index < MOTOR_MAP_MAX && state->config.home_kp_by_index_set[index]) {
        *kp = state->config.home_kp_by_index[index];
    }
    if (index < MOTOR_MAP_MAX && state->config.home_kd_by_index_set[index]) {
        *kd = state->config.home_kd_by_index[index];
    }
}

static int console_probe_motors(flash_state *state, unsigned int timeout_ms)
{
    unsigned int before[MOTOR_MAP_MAX];
    unsigned int old_bus = state->bus;
    unsigned int old_id = state->boot_id;
    bool old_monitor = state->show_can_output;
    bool old_input = state->show_motor_input;
    int saved_stdout = -1;
    int saved_stderr = -1;
    bool output_silenced = false;
    uint64_t deadline;
    size_t i;
    size_t found = 0u;
    uint64_t timeout_before[CANFD_DEVICE_NUM];
    unsigned int bus;

    if (console_require_power(state) != 0) {
        return -1;
    }
    state->show_can_output = false;
    state->show_motor_input = false;
    frame_ring_clear(&state->frames);
    for (bus = 0u; bus < CANFD_DEVICE_NUM; bus++) {
        timeout_before[bus] = state->can_stats[bus].reply_timeouts;
    }
    for (i = 0u; i < state->config.entry_count; i++) {
        before[i] = state->motors[i].rx_count;
        state->motors[i].online = false;
    }
    printf("motor_scan: start total=%zu buses=%u\n",
           state->config.entry_count, (unsigned int)CANFD_DEVICE_NUM);
    if (console_silence_process_output(&saved_stdout, &saved_stderr) == 0) {
        output_silenced = true;
    }
    for (i = 0u; i < state->config.entry_count; i++) {
        const motor_map_entry *m = &state->config.entries[i];

        console_use_motor(state, m);
        console_expect_reply(state, m->bus);
        send_debug_mit(state, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        sleep_ms(5u);
    }
    if (output_silenced) {
        console_restore_process_output(saved_stdout, saved_stderr);
    }
    state->bus = old_bus;
    state->boot_id = old_id;
    update_boot_ids(state);

    deadline = time_us() + (uint64_t)timeout_ms * 1000ULL;
    while (!stop_requested && time_us() < deadline) {
        sleep_ms(10u);
    }
    console_record_timeouts(state, before, -1);
    found = console_update_online_from_rx_delta(state, before);
    console_print_motor_offline_rows(state);
    for (bus = 0u; bus < CANFD_DEVICE_NUM; bus++) {
        uint64_t new_timeouts = state->can_stats[bus].reply_timeouts - timeout_before[bus];

        if (new_timeouts != 0u || state->can_stats[bus].tx_failed != 0u) {
            printf("%s bus=%u %s=%llu %s=%llu\n",
                   console_text(state, "[CAN 警告]", "[CAN WARNING]"),
                   bus,
                   console_text(state, "本次回复超时", "new_reply_timeouts"),
                   (unsigned long long)new_timeouts,
                   console_text(state, "累计发送失败", "total_tx_failed"),
                   (unsigned long long)state->can_stats[bus].tx_failed);
        }
    }
    printf("motor_scan: done total=%zu success=%zu failed=%zu\n",
           state->config.entry_count, found, state->config.entry_count - found);
    state->show_can_output = old_monitor;
    state->show_motor_input = old_input;
    return found == 0u ? -1 : 0;
}

static int console_send_special(flash_state *state,
                                int selected_slot,
                                uint8_t command,
                                const char *name)
{
    unsigned int before[MOTOR_MAP_MAX];
    bool sent_ok[MOTOR_MAP_MAX];
    unsigned int old_bus = state->bus;
    unsigned int old_id = state->boot_id;
    bool old_monitor = state->show_can_output;
    bool old_input = state->show_motor_input;
    int saved_stdout = -1;
    int saved_stderr = -1;
    bool output_silenced = false;
    bool quiet_all_enable_disable = selected_slot < 0 &&
                                    (command == BXI_MOTOR_CMD_ENABLE ||
                                     command == BXI_MOTOR_CMD_DISABLE);
    uint64_t sent_us[MOTOR_MAP_MAX] = {0};
    size_t i;
    size_t total = 0u;
    size_t sent = 0u;
    size_t failed = 0u;

    if (console_require_power(state) != 0) {
        return -1;
    }
    memset(sent_ok, 0, sizeof(sent_ok));
    for (i = 0u; i < state->config.entry_count; i++) {
        if (selected_slot < 0 || i == (size_t)selected_slot) {
            total++;
        }
    }
    for (i = 0u; i < state->config.entry_count; i++) {
        before[i] = state->motors[i].rx_count;
        if (selected_slot >= 0 && i != (size_t)selected_slot) {
            continue;
        }
        if (command == BXI_MOTOR_CMD_ZERO && motor_may_be_enabled(&state->motors[i])) {
            printf("%s: start total=%zu\n", name, total);
            printf("[motor%02u]: failed reason=enabled bus=%u id=%u\n",
                   state->config.entries[i].index,
                   state->config.entries[i].bus,
                   state->config.entries[i].id);
            printf("%s: done total=%zu success=%zu failed=1\n",
                   name, total, total - 1u);
            return -1;
        }
    }
    printf("%s: start total=%zu\n", name, total);
    frame_ring_clear(&state->frames);
    if (quiet_all_enable_disable) {
        state->show_can_output = false;
        state->show_motor_input = false;
        output_silenced = console_silence_process_output(&saved_stdout, &saved_stderr) == 0;
    }
    for (i = 0u; i < state->config.entry_count; i++) {
        const motor_map_entry *m = &state->config.entries[i];

        if (selected_slot >= 0 && i != (size_t)selected_slot) {
            continue;
        }
        console_use_motor(state, m);
        console_expect_reply(state, m->bus);
        sent_us[i] = monotonic_time_us();
        if (send_debug_special(state, command) == 0) {
            sent_ok[i] = true;
            sent++;
        }
    }
    state->bus = old_bus;
    state->boot_id = old_id;
    update_boot_ids(state);
    sleep_ms(state->config.scan_timeout_ms);
    if (output_silenced) {
        console_restore_process_output(saved_stdout, saved_stderr);
    }
    state->show_can_output = old_monitor;
    state->show_motor_input = old_input;
    console_record_timeouts(state, before, selected_slot);

    for (i = 0u; i < state->config.entry_count; i++) {
        if (selected_slot >= 0 && i != (size_t)selected_slot) {
            continue;
        }
        motor_runtime *runtime = &state->motors[i];
        if (runtime->disable_unconfirmed) {
            if (sent_ok[i] && runtime->last_enable_feedback_us >= sent_us[i] &&
                (command == BXI_MOTOR_CMD_ENABLE || command == BXI_MOTOR_CMD_DISABLE)) {
                if (!runtime->mit_aux_enabled)
                    runtime->enabled = command == BXI_MOTOR_CMD_ENABLE;
                if (runtime->enabled == (command == BXI_MOTOR_CMD_ENABLE))
                    runtime->disable_unconfirmed = false;
            }
            if (sent_ok[i] && runtime->disable_unconfirmed) {
                sent_ok[i] = false;
                --sent;
                fprintf(stderr, "%s: motor%02u state still unconfirmed\n",
                        name, state->config.entries[i].index);
            }
            continue;
        }
        if (command == BXI_MOTOR_CMD_ENABLE) {
            state->motors[i].enabled = state->motors[i].rx_count != before[i];
        } else if (command == BXI_MOTOR_CMD_DISABLE) {
            if (state->motors[i].rx_count != before[i]) {
                state->motors[i].enabled = false;
            }
        }
    }
    failed = total - sent;
    for (i = 0u; i < state->config.entry_count; i++) {
        const motor_map_entry *m = &state->config.entries[i];
        const char *status;

        if (selected_slot >= 0 && i != (size_t)selected_slot) {
            continue;
        }
        if (sent_ok[i]) {
            if (selected_slot < 0) {
                continue;
            }
            status = "success";
        } else {
            status = "failed";
        }
        printf("[motor%02u]: %s bus=%u id=%u\n", m->index, status, m->bus, m->id);
    }
    printf("%s: done total=%zu success=%zu failed=%zu\n",
           name, total, sent, failed);
    return sent == 0u ? -1 : 0;
}

static int console_can_warmup(flash_state *state,
                              unsigned int count,
                              unsigned int period_ms,
                              bool online_only)
{
    unsigned int old_bus;
    unsigned int old_id;
    bool old_monitor;
    bool old_input;
    int saved_stdout = -1;
    int saved_stderr = -1;
    bool output_silenced = false;
    unsigned int sent = 0u;
    size_t candidate_count = 0u;
    size_t cursor = 0u;
    size_t i;

    if (state == NULL || state->config.entry_count == 0u || count == 0u) {
        return 0;
    }
    old_bus = state->bus;
    old_id = state->boot_id;
    old_monitor = state->show_can_output;
    old_input = state->show_motor_input;
    if (period_ms == 0u) {
        period_ms = 1u;
    }

    for (i = 0u; i < state->config.entry_count; i++) {
        if (!online_only || state->motors[i].online) {
            candidate_count++;
        }
    }
    if (candidate_count == 0u) {
        return 0;
    }
    state->show_can_output = false;
    state->show_motor_input = false;
    if (console_silence_process_output(&saved_stdout, &saved_stderr) == 0) {
        output_silenced = true;
    }

    while (!stop_requested && sent < count) {
        const motor_map_entry *m = NULL;
        size_t tries;

        for (tries = 0u; tries < state->config.entry_count; tries++) {
            size_t slot = (cursor + tries) % state->config.entry_count;

            if (!online_only || state->motors[slot].online) {
                m = &state->config.entries[slot];
                cursor = (slot + 1u) % state->config.entry_count;
                break;
            }
        }
        if (m == NULL) {
            break;
        }

        console_use_motor(state, m);
        if (send_debug_mit(state, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f) != 0) {
            break;
        }
        sent++;
        sleep_ms(period_ms);
    }

    if (output_silenced) {
        console_restore_process_output(saved_stdout, saved_stderr);
    }
    state->bus = old_bus;
    state->boot_id = old_id;
    update_boot_ids(state);
    state->show_can_output = old_monitor;
    state->show_motor_input = old_input;

    (void)candidate_count;
    return sent == count ? 0 : -1;
}

static size_t console_print_motor_offline_rows(const flash_state *state)
{
    size_t i;
    size_t success = 0u;
    size_t failed;
    bool print_online;

    for (i = 0u; i < state->config.entry_count; i++) {
        if (state->motors[i].online) {
            success++;
        }
    }
    failed = state->config.entry_count - success;
    if (failed == 0u) {
        return success;
    }
    print_online = success != 0u && success <= failed;

    for (i = 0u; i < state->config.entry_count; i++) {
        const motor_map_entry *m = &state->config.entries[i];

        if (print_online && state->motors[i].online) {
            console_print_motor_presence_row(m, "online");
        } else if (!print_online && !state->motors[i].online) {
            console_print_motor_presence_row(m, "offline");
        }
    }

    return success;
}

static size_t console_update_online_from_rx_delta(flash_state *state,
                                                  const unsigned int *before)
{
    size_t i;
    size_t found = 0u;

    for (i = 0u; i < state->config.entry_count; i++) {
        if (state->motors[i].rx_count != before[i]) {
            state->motors[i].online = true;
            found++;
        } else {
            state->motors[i].online = false;
        }
    }
    return found;
}

static void console_scan_online_versions(flash_state *state)
{
    enum {
        CONFIG_VERSION_REG = 0x7cu,
    };
    unsigned int old_bus = state->bus;
    unsigned int old_id = state->boot_id;
    bool old_monitor = state->show_can_output;
    bool old_input = state->show_motor_input;
    int saved_stdout = -1;
    int saved_stderr = -1;
    bool output_silenced = false;
    size_t total = 0u;
    size_t succeeded = 0u;
    size_t failed = 0u;
    size_t i;

    for (i = 0u; i < state->config.entry_count; i++) {
        if (state->motors[i].online) {
            total++;
        }
    }
    if (total == 0u) {
        return;
    }

    printf("version_scan: start total=%zu\n", total);
    state->show_can_output = false;
    state->show_motor_input = false;
    if (console_silence_process_output(&saved_stdout, &saved_stderr) == 0) {
        output_silenced = true;
    }

    for (i = 0u; i < state->config.entry_count && !stop_requested; i++) {
        const motor_map_entry *m = &state->config.entries[i];
        motor_runtime *r = &state->motors[i];
        uint32_t config_version = 0u;
        bool config_ok;

        if (!r->online) {
            continue;
        }
        config_ok = console_read_motor_register(state, m, CONFIG_VERSION_REG, &config_version);
        r->config_version_valid = config_ok;
        if (config_ok) {
            r->config_version = config_version;
        }
        if (!r->fw_version_valid && config_ok) {
            r->fw_version_valid = true;
            r->fw_version_major = (config_version >> 8) & 0xffu;
            r->fw_version_minor = config_version & 0xffu;
        }
        if (r->fw_version_valid && r->config_version_valid) {
            succeeded++;
        } else {
            failed++;
        }
    }

    if (output_silenced) {
        console_restore_process_output(saved_stdout, saved_stderr);
    }
    for (i = 0u; i < state->config.entry_count; i++) {
        const motor_map_entry *m = &state->config.entries[i];
        const motor_runtime *r = &state->motors[i];

        if (!r->online || (r->fw_version_valid && r->config_version_valid)) {
            continue;
        }
        printf("[motor%02u]: failed bus=%u id=%u reason=%s%s%s\n",
               m->index, m->bus, m->id,
               !r->fw_version_valid ? "fw_version" : "",
               (!r->fw_version_valid && !r->config_version_valid) ? "," : "",
               !r->config_version_valid ? "config_version" : "");
    }
    printf("version_scan: done total=%zu success=%zu failed=%zu\n",
           total, succeeded, failed);

    state->bus = old_bus;
    state->boot_id = old_id;
    update_boot_ids(state);
    state->show_can_output = old_monitor;
    state->show_motor_input = old_input;
}

static int console_power_on(flash_state *state)
{
    bool old_monitor = state->show_can_output;
    bool old_input = state->show_motor_input;
    unsigned int before[MOTOR_MAP_MAX];
    size_t i;
    size_t passive_found;
    size_t success;
    int ret;

    if (state->motor_power_on) {
        printf("%s\n", console_text(state,
               "电机电源已经开启，重新扫描电机",
               "motor power is already ON; rescanning motors"));
        return console_probe_motors(state, state->config.scan_timeout_ms);
    }
    if (motor_pwr_set(1u) < 0) {
        fprintf(stderr, "%s\n", console_text(state,
                "电机上电失败：motor_pwr_set(1)",
                "motor_pwr_set(1) failed"));
        return -1;
    }
    state->motor_power_on = true;
    state->show_can_output = false;
    state->show_motor_input = false;
    for (i = 0u; i < state->config.entry_count; i++) {
        before[i] = state->motors[i].rx_count;
        state->motors[i].online = false;
    }
    if (state->config.chinese_ui) {
        if ((state->config.power_on_wait_ms % 1000u) == 0u) {
            printf("power_on: start 电源已开启 wait=%us\n",
                   state->config.power_on_wait_ms / 1000u);
        } else {
            printf("power_on: start 电源已开启 wait=%.3fs\n",
                   (double)state->config.power_on_wait_ms / 1000.0);
        }
    } else {
        if ((state->config.power_on_wait_ms % 1000u) == 0u) {
            printf("power_on: start power=on wait=%us\n",
                   state->config.power_on_wait_ms / 1000u);
        } else {
            printf("power_on: start power=on wait=%.3fs\n",
                   (double)state->config.power_on_wait_ms / 1000.0);
        }
    }
    console_quiet_sleep_ms(state->config.power_on_wait_ms);
    passive_found = console_update_online_from_rx_delta(state, before);
    if (passive_found != 0u) {
        success = console_print_motor_offline_rows(state);
        console_can_warmup(state,
                           state->config.can_warmup_count,
                           state->config.can_warmup_period_ms,
                           true);
        console_scan_online_versions(state);
        printf("power_on: done total=%zu success=%zu failed=%zu\n",
               state->config.entry_count, success, state->config.entry_count - success);
        state->show_can_output = old_monitor;
        state->show_motor_input = old_input;
        return 0;
    }

    printf("power_on: passive=0, active_scan=start\n");
    ret = console_probe_motors(state, state->config.scan_timeout_ms);
    if (ret == 0) {
        console_can_warmup(state,
                           state->config.can_warmup_count,
                           state->config.can_warmup_period_ms,
                           true);
        console_scan_online_versions(state);
    }
    {
        size_t online = 0u;

        for (i = 0u; i < state->config.entry_count; i++) {
            if (state->motors[i].online) {
                online++;
            }
        }
        printf("power_on: done total=%zu success=%zu failed=%zu\n",
               state->config.entry_count, online, state->config.entry_count - online);
    }
    state->show_can_output = old_monitor;
    state->show_motor_input = old_input;
    return ret;
}

static int console_power_off(flash_state *state)
{
    size_t i;
    bool any_enabled = false;

    printf("power_off: start total=1\n");
    if (!state->motor_power_on) {
        printf("power_off: done total=1 success=1 failed=0 already_off\n");
        return 0;
    }
    for (i = 0u; i < state->config.entry_count; i++) {
        any_enabled |= motor_may_be_enabled(&state->motors[i]);
    }
    if (any_enabled) {
        console_send_special(state, -1, BXI_MOTOR_CMD_DISABLE, "mit_disable_all");
    }
    if (motor_pwr_set(0u) < 0) {
        fprintf(stderr, "[power]: failed reason=motor_pwr_set_off\n");
        fprintf(stderr, "power_off: done total=1 success=0 failed=1\n");
        return -1;
    }
    console_quiet_sleep_ms(300u);
    state->motor_power_on = false;
    for (i = 0u; i < state->config.entry_count; i++) {
        state->motors[i].online = false;
        state->motors[i].enabled = false;
        state->motors[i].disable_unconfirmed = false;
    }
    printf("power_off: done total=1 success=1 failed=0\n");
    return 0;
}

static int console_motor_probe(flash_state *state)
{
    int power_on_ret;
    int power_off_ret;
    size_t online = 0u;
    size_t i;

    if (state->motor_power_on) {
        printf("%s\n", console_text(state,
               "motor_probe 被拒绝：电机已经上电，请先执行 power_off",
               "motor_probe refused: motor power is already ON; run power_off first"));
        return -1;
    }

    printf("motor_probe: start total=%zu\n", state->config.entry_count);
    power_on_ret = console_power_on(state);

    if (state->motor_power_on) {
        console_print_motors(state);
        for (i = 0u; i < state->config.entry_count; i++) {
            if (state->motors[i].online) {
                online++;
            }
        }
    }

    power_off_ret = console_power_off(state);
    printf("motor_probe: done total=%zu success=%zu failed=%zu power_on=%s power_off=%s\n",
           state->config.entry_count,
           online,
           state->config.entry_count - online,
           power_on_ret == 0 ? "OK" : "FAIL",
           power_off_ret == 0 ? "OK" : "FAIL");

    return power_on_ret == 0 && power_off_ret == 0 ? 0 : -1;
}

static int console_motor_set(flash_state *state, int argc, char **argv)
{
    unsigned int index;
    float pos, torque, vel, kp, kd;
    size_t slot;
    const motor_map_entry *motor;
    const bxi_motor_limits *limits;

    if (argc != 7 || console_parse_index_arg(argv[1], &index) != 0 ||
        parse_float_arg(argv[2], &pos) != 0 ||
        parse_float_arg(argv[3], &torque) != 0 ||
        parse_float_arg(argv[4], &vel) != 0 ||
        parse_float_arg(argv[5], &kp) != 0 ||
        parse_float_arg(argv[6], &kd) != 0) {
        printf("%s: mit_set <index00> <pos> <torque> <vel> <kp> <kd>\n",
               console_text(state, "用法", "usage"));
        return -1;
    }
    if (console_require_power(state) != 0) {
        return -1;
    }
    motor = console_motor_by_index(state, index, &slot);
    if (motor == NULL) {
        printf("%s: %u\n", console_text(state,
               "未知的电机序号", "unknown motor index"), index);
        return -1;
    }
    printf("mit_set: start total=1 index=%02u bus=%u id=%u\n",
           motor->index, motor->bus, motor->id);
    if (!motor_ready_for_control(&state->motors[slot])) {
        printf("[motor%02u]: failed bus=%u id=%u reason=not_enabled\n",
               motor->index, motor->bus, motor->id);
        printf("mit_set: done total=1 success=0 failed=1\n");
        return -1;
    }
    limits = limits_for_entry(state, motor);
    if (!isfinite(pos) || !isfinite(torque) || !isfinite(vel) ||
        !isfinite(kp) || !isfinite(kd) ||
        pos < limits->p_min || pos > limits->p_max ||
        vel < limits->v_min || vel > limits->v_max ||
        torque < limits->t_min || torque > limits->t_max ||
        kp < limits->kp_min || kp > limits->kp_max ||
        kd < limits->kd_min || kd > limits->kd_max) {
        printf("[motor%02u]: failed bus=%u id=%u reason=out_of_range "
               "p[%g,%g] torque[%g,%g] vel[%g,%g] kp[%g,%g] kd[%g,%g]\n",
               motor->index, motor->bus, motor->id,
               limits->p_min, limits->p_max,
               limits->t_min, limits->t_max,
               limits->v_min, limits->v_max,
               limits->kp_min, limits->kp_max,
               limits->kd_min, limits->kd_max);
        printf("mit_set: done total=1 success=0 failed=1\n");
        return -1;
    }
    console_use_motor(state, motor);
    {
        unsigned int before[MOTOR_MAP_MAX] = {0u};
        uint64_t deadline;
        int send_ret;

        before[slot] = state->motors[slot].rx_count;
        console_expect_reply(state, motor->bus);
        send_ret = send_debug_mit(state, pos, vel, kp, kd, torque);
        deadline = time_us() + (uint64_t)state->config.scan_timeout_ms * 1000ULL;
        while (send_ret == 0 && !stop_requested && time_us() < deadline &&
               state->motors[slot].rx_count == before[slot]) {
            sleep_ms(5u);
        }
        console_record_timeouts(state, before, (int)slot);
        printf("[motor%02u]: %s bus=%u id=%u\n",
               motor->index, send_ret == 0 ? "success" : "failed",
               motor->bus, motor->id);
        printf("mit_set: done total=1 success=%u failed=%u\n",
               send_ret == 0 ? 1u : 0u, send_ret == 0 ? 0u : 1u);
        return send_ret;
    }
}

enum {
    CONSOLE_CONTROL_PERIOD_US = 1000u,
    CONSOLE_CONTROL_FEEDBACK_TIMEOUT_US = 50000u,
    CONSOLE_CONTROL_REPORT_PERIOD_US = 100000u,
    CONSOLE_CONTROL_MAX_DURATION_MS = 600000u,
};

typedef struct
{
    bool position_mode;
    float target;
    float sine_amplitude;
    double sine_rate_rad_s;
    motor_control_gains gains;
    float max_velocity;
    float max_torque;
    unsigned int duration_ms;
} console_control_config;

static void console_control_sleep_until(uint64_t deadline_us)
{
    struct timespec deadline;

    deadline.tv_sec = (time_t)(deadline_us / 1000000ULL);
    deadline.tv_nsec = (long)(deadline_us % 1000000ULL) * 1000L;
    while (!stop_requested &&
           clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL) == EINTR) {
    }
}

static bool console_control_feedback(flash_state *state,
                                      const motor_map_entry *motor,
                                      uint64_t since_us,
                                      rx_can_frame *latest)
{
    rx_can_frame frame;
    bool found = false;

    for (size_t i = 0u; i < FRAME_RING_SIZE &&
         frame_ring_pop(&state->frames, &frame, 0u); i++) {
        if (frame.monotonic_us >= since_us && frame.bus == motor->bus &&
            mit_reply_frame_matches(&frame, motor->id)) {
            *latest = frame;
            since_us = frame.monotonic_us;
            found = true;
        }
    }
    return found;
}

static float console_control_torque(const console_control_config *config,
                                     const bxi_motor_reply *reply,
                                     double target,
                                     double velocity_feedforward,
                                     double dt,
                                     double *integral,
                                     double *target_velocity)
{
    double error;
    double proportional;
    double output;
    double increment;

    *target_velocity = target;
    if (config->position_mode) {
        /* For a fixed target, the reference velocity is zero. */
        *target_velocity = velocity_feedforward +
                           config->gains.position_kp * (target - reply->position) +
                           config->gains.position_kd * (velocity_feedforward - reply->velocity);
        *target_velocity = fmin(fmax(*target_velocity, -config->max_velocity), config->max_velocity);
    }

    error = *target_velocity - reply->velocity;
    proportional = config->gains.velocity_kp * error;
    output = proportional + *integral;
    increment = config->gains.velocity_ki * error * dt;
    /* Stop integrating into saturation, but allow the integral to unwind. */
    increment = fmax(increment, fmin(0.0, -config->max_torque - output));
    increment = fmin(increment, fmax(0.0, config->max_torque - output));
    *integral = fmin(fmax(*integral + increment, -config->max_torque), config->max_torque);
    return (float)fmin(fmax(proportional + *integral, -config->max_torque), config->max_torque);
}

static int console_run_closed_loop(flash_state *state,
                                    const motor_map_entry *motor,
                                    size_t slot,
                                    const console_control_config *config)
{
    bool sine_mode = config->sine_amplitude > 0.0f;
    const char *name = sine_mode ? "position_sine" : (config->position_mode ? "position" : "speed");
    const char *failure = NULL;
    bool mit_aux_enabled = state->motors[slot].mit_aux_enabled;
    unsigned int old_bus = state->bus;
    unsigned int old_id = state->boot_id;
    bxi_motor_limits old_limits = state->limits;
    bool old_monitor = state->show_can_output;
    bool old_input = state->show_motor_input;
    uint64_t sent_us;
    uint64_t next_tick_us;
    uint64_t start_us = 0u;
    uint64_t end_us = 0u;
    uint64_t next_report_us = 0u;
    uint64_t last_feedback_us = 0u;
    unsigned int updates = 0u;
    double integral = 0.0;
    double center = config->target;
    double target_velocity = 0.0;
    float torque = 0.0f;
    bxi_motor_reply reply = {0};

    printf("%s: start index=%02u bus=%u id=%u duration_ms=%u period_ms=%u vel_kp=%g vel_ki=%g",
           name, motor->index, motor->bus, motor->id, config->duration_ms,
           CONSOLE_CONTROL_PERIOD_US / 1000u, config->gains.velocity_kp, config->gains.velocity_ki);
    if (sine_mode) {
        printf(" amplitude=%g freq_hz=%g", config->sine_amplitude,
               config->sine_rate_rad_s / (2.0 * M_PI));
    } else {
        printf(" target=%g", config->target);
    }
    printf("\n");
    state->show_can_output = false;
    state->show_motor_input = false;
    console_use_motor(state, motor);
    frame_ring_clear(&state->frames);

    sent_us = monotonic_time_us();
    next_tick_us = sent_us + CONSOLE_CONTROL_PERIOD_US;
    if (send_debug_mit(state, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f) != 0) {
        failure = "send_error";
    }
    while (failure == NULL && !stop_requested) {
        rx_can_frame frame;
        uint64_t now_us;
        double target = config->target;
        double velocity_feedforward = 0.0;
        double dt;
        int unpack_ret;

        console_control_sleep_until(end_us != 0u && end_us < next_tick_us ? end_us : next_tick_us);
        now_us = monotonic_time_us();
        if (stop_requested || (end_us != 0u && now_us >= end_us)) {
            break;
        }
        next_tick_us += CONSOLE_CONTROL_PERIOD_US;
        if (next_tick_us <= now_us) {
            next_tick_us = now_us + CONSOLE_CONTROL_PERIOD_US;
        }
        if (now_us - sent_us >= CONSOLE_CONTROL_FEEDBACK_TIMEOUT_US) {
            failure = "feedback_timeout";
            break;
        }
        if (!console_control_feedback(state, motor, sent_us, &frame)) {
            continue;
        }

        if (mit_aux_enabled) {
            unpack_ret = bxi_motor_unpack_reply(frame.data, frame.len, &state->limits, &reply);
        } else {
            unpack_ret = bxi_motor_unpack_reply_legacy_ntc(frame.data, frame.len, &state->limits, &reply);
        }
        if (unpack_ret != 0 || !isfinite(reply.position) || !isfinite(reply.velocity)) {
            failure = "invalid_feedback";
            break;
        }
        if (reply.aux_valid && reply.aux_payload_valid && reply.aux_id == 0x7u &&
            (reply.aux_payload & (1u << 4)) == 0u) {
            failure = "not_enabled";
            break;
        }
        if (end_us == 0u) {
            if (sine_mode) {
                center = reply.position;
                if (center - config->sine_amplitude < state->limits.p_min ||
                    center + config->sine_amplitude > state->limits.p_max) {
                    printf("position_sine: center=%g amplitude=%g p=[%g,%g]\n",
                           center, config->sine_amplitude, state->limits.p_min, state->limits.p_max);
                    failure = "trajectory_out_of_range";
                    break;
                }
                printf("position_sine: center=%g\n", center);
            }
            start_us = now_us;
            end_us = start_us + (uint64_t)config->duration_ms * 1000ULL;
        }
        if (sine_mode) {
            double phase = config->sine_rate_rad_s * ((now_us - start_us) / 1000000.0);

            target = center + config->sine_amplitude * sin(phase);
            velocity_feedforward = config->sine_amplitude * config->sine_rate_rad_s * cos(phase);
        }
        dt = last_feedback_us == 0u ? 0.0 : (frame.monotonic_us - last_feedback_us) / 1000000.0;
        torque = console_control_torque(config, &reply, target, velocity_feedforward, dt,
                                        &integral, &target_velocity);
        last_feedback_us = frame.monotonic_us;

        sent_us = monotonic_time_us();
        if (stop_requested || sent_us >= end_us) {
            break;
        }
        if (sent_us - last_feedback_us >= CONSOLE_CONTROL_FEEDBACK_TIMEOUT_US) {
            failure = "feedback_timeout";
            break;
        }
        if (send_debug_mit(state, 0.0f, 0.0f, 0.0f, 0.0f, torque) != 0) {
            failure = "send_error";
            break;
        }
        updates++;
        if (sent_us >= next_report_us) {
            printf("[motor%02u]: elapsed_ms=%llu pos=%g vel=%g target_vel=%g torque_cmd=%g torque=%g",
                   motor->index, (unsigned long long)((sent_us - start_us) / 1000ULL),
                   reply.position, reply.velocity, target_velocity, torque, reply.torque);
            if (sine_mode) {
                printf(" target_pos=%g trajectory_vel=%g", target, velocity_feedforward);
            }
            printf("\n");
            next_report_us = sent_us + CONSOLE_CONTROL_REPORT_PERIOD_US;
        }
    }

    sent_us = monotonic_time_us();
    if (send_debug_mit(state, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f) != 0) {
        if (failure == NULL) {
            failure = "zero_torque_send_error";
        }
    } else if (failure == NULL && !stop_requested) {
        rx_can_frame frame;
        uint64_t deadline_us = sent_us + CONSOLE_CONTROL_FEEDBACK_TIMEOUT_US;
        bool received = false;

        while (!stop_requested && monotonic_time_us() < deadline_us) {
            if (console_control_feedback(state, motor, sent_us, &frame)) {
                received = frame.monotonic_us < deadline_us;
                break;
            }
            console_control_sleep_until(monotonic_time_us() + 1000u);
        }
        if (!stop_requested && !received) {
            failure = "zero_torque_feedback_timeout";
        }
    }
    if (failure != NULL || stop_requested) {
        printf("[motor%02u]: %s\n", motor->index,
               failure != NULL ? failure : "interrupted");
        console_send_special(state, (int)slot, BXI_MOTOR_CMD_DISABLE, "mit_disable_single");
    }

    state->bus = old_bus;
    state->boot_id = old_id;
    state->limits = old_limits;
    update_boot_ids(state);
    state->show_can_output = old_monitor;
    state->show_motor_input = old_input;
    printf("%s: done index=%02u updates=%u result=%s\n",
           name, motor->index, updates, failure != NULL || stop_requested ? "failed" : "success");
    return failure != NULL || stop_requested ? -1 : 0;
}

static int console_load_closed_loop_defaults(const flash_state *state,
                                             const motor_map_entry *motor,
                                             console_control_config *config)
{
    motor_map_config file_config;
    const motor_type_config *type;
    const motor_type_control *control;

    if (load_motor_map_config(state->config_path, &file_config) != 0) {
        return -1;
    }
    type = find_type_config(&file_config, motor->type);
    if (type == NULL || !motor_type_control_gains(&type->control, &config->gains)) {
        fprintf(stderr, "%s: %s %s\n", state->config_path,
                console_text(state, "缺少闭环参数，电机型号", "missing closed-loop parameters for motor type"),
                motor->type);
        return -1;
    }

    control = &type->control;
    config->max_velocity = control->max_velocity;
    config->max_torque = control->max_torque;
    return 0;
}

static int console_run_motor_control(flash_state *state, const motor_map_entry *motor,
                                     size_t slot, const console_control_config *config)
{
    const bxi_motor_limits *limits = limits_for_entry(state, motor);
    bool position_mode = config->position_mode;

    if (!isfinite(config->target) ||
        config->duration_ms < CONSOLE_CONTROL_PERIOD_US / 1000u ||
        config->duration_ms > CONSOLE_CONTROL_MAX_DURATION_MS ||
        (position_mode && ((config->sine_amplitude == 0.0f &&
                            (config->target < limits->p_min || config->target > limits->p_max)) ||
                           !isfinite(config->max_velocity) || config->max_velocity <= 0.0f ||
                           config->max_velocity > fminf(-limits->v_min, limits->v_max) ||
                           config->sine_amplitude * config->sine_rate_rad_s > config->max_velocity)) ||
        (!position_mode && (config->target < limits->v_min || config->target > limits->v_max)) ||
        !isfinite(config->max_torque) || config->max_torque <= 0.0f ||
        config->max_torque > fminf(-limits->t_min, limits->t_max) ||
        limits->kp_min > 0.0f || limits->kd_min > 0.0f) {
        printf("[motor%02u]: invalid_control_parameters p=[%g,%g] vel=[%g,%g] torque=[%g,%g]\n",
               motor->index, limits->p_min, limits->p_max, limits->v_min, limits->v_max,
               limits->t_min, limits->t_max);
        return -1;
    }
    if (console_require_power(state) != 0) {
        return -1;
    }
    if (!motor_ready_for_control(&state->motors[slot])) {
        printf("[motor%02u]: failed bus=%u id=%u reason=not_enabled\n",
               motor->index, motor->bus, motor->id);
        return -1;
    }

    state->control_gains[slot] = config->gains;
    return console_run_closed_loop(state, motor, slot, config);
}

static int console_closed_loop(flash_state *state, int argc, char **argv, bool position_mode)
{
    console_control_config config = {0};
    bool use_config = argc == 4;
    bool set_position_gains = use_config || (position_mode && argc != 6);
    bool set_velocity_gains = use_config || !position_mode || argc == 10;
    unsigned int index;
    size_t slot;
    const motor_map_entry *motor;
    const motor_control_gains *saved;
    int velocity_arg = position_mode ? 5 : 3;

    config.position_mode = position_mode;
    if ((!use_config && (position_mode ? (argc != 6 && argc != 8 && argc != 10) : argc != 7)) ||
        console_parse_index_arg(argv[1], &index) != 0 ||
        parse_float_arg(argv[2], &config.target) != 0 ||
        (use_config && !isfinite(config.target)) ||
        parse_uint_arg(argv[argc - 1], &config.duration_ms) != 0 ||
        (!use_config &&
         ((set_position_gains && (parse_float_arg(argv[3], &config.gains.position_kp) != 0 ||
                                 parse_float_arg(argv[4], &config.gains.position_kd) != 0)) ||
          (set_velocity_gains && (parse_float_arg(argv[velocity_arg], &config.gains.velocity_kp) != 0 ||
                                 parse_float_arg(argv[velocity_arg + 1], &config.gains.velocity_ki) != 0)) ||
          (position_mode && parse_float_arg(argv[argc - 3], &config.max_velocity) != 0) ||
          parse_float_arg(argv[argc - 2], &config.max_torque) != 0))) {
        printf("%s: %s | %s\n", console_text(state, "用法", "usage"),
               position_mode ? POSITION_CONTROL_CONFIG_USAGE : SPEED_CONTROL_CONFIG_USAGE,
               position_mode ? POSITION_CONTROL_USAGE : SPEED_CONTROL_USAGE);
        return -1;
    }
    motor = console_motor_by_index(state, index, &slot);
    if (motor == NULL) {
        printf("%s: %02u\n", console_text(state, "未知的电机序号", "unknown motor index"), index);
        return -1;
    }
    if (use_config && console_load_closed_loop_defaults(state, motor, &config) != 0) {
        return -1;
    }
    if (!isfinite(config.gains.position_kp) || config.gains.position_kp < 0.0f ||
        !isfinite(config.gains.position_kd) || config.gains.position_kd < 0.0f ||
        !isfinite(config.gains.velocity_kp) || config.gains.velocity_kp < 0.0f ||
        !isfinite(config.gains.velocity_ki) || config.gains.velocity_ki < 0.0f) {
        printf("[motor%02u]: %s\n", motor->index,
               console_text(state, "增益必须为有限的非负数", "gains must be finite and non-negative"));
        return -1;
    }

    saved = &state->control_gains[slot];
    config.gains.position_set = set_position_gains || saved->position_set;
    config.gains.velocity_set = set_velocity_gains || saved->velocity_set;
    if (!set_position_gains) {
        config.gains.position_kp = saved->position_kp;
        config.gains.position_kd = saved->position_kd;
    }
    if (!set_velocity_gains) {
        config.gains.velocity_kp = saved->velocity_kp;
        config.gains.velocity_ki = saved->velocity_ki;
    }
    if (position_mode && !config.gains.position_set) {
        printf("[motor%02u]: %s\n", motor->index,
               console_text(state, "请先用 position 设置位置 Kp/Kd",
                            "set position Kp/Kd with position first"));
        return -1;
    }
    if (config.duration_ms == 0u) {
        state->control_gains[slot] = config.gains;
        if (set_velocity_gains) {
            printf("speed: gains index=%02u vel_kp=%g vel_ki=%g\n",
                   motor->index, config.gains.velocity_kp, config.gains.velocity_ki);
        }
        if (position_mode) {
            printf("position: gains index=%02u pos_kp=%g pos_kd=%g\n",
                   motor->index, config.gains.position_kp, config.gains.position_kd);
        }
        return 0;
    }
    if (!config.gains.velocity_set) {
        printf("[motor%02u]: %s\n", motor->index,
               console_text(state, "请先用 speed 设置速度 Kp/Ki",
                            "set velocity Kp/Ki with speed first"));
        return -1;
    }

    return console_run_motor_control(state, motor, slot, &config);
}

static int console_position_sine(flash_state *state, int argc, char **argv)
{
    console_control_config config = {.position_mode = true};
    const motor_map_entry *motor;
    unsigned int index;
    size_t slot;
    float frequency_hz;

    if (argc != 5 || console_parse_index_arg(argv[1], &index) != 0 ||
        parse_float_arg(argv[2], &config.sine_amplitude) != 0 ||
        parse_float_arg(argv[3], &frequency_hz) != 0 ||
        parse_uint_arg(argv[4], &config.duration_ms) != 0 ||
        !isfinite(config.sine_amplitude) || config.sine_amplitude <= 0.0f ||
        !isfinite(frequency_hz) || frequency_hz <= 0.0f || frequency_hz > 2.0f ||
        config.duration_ms < CONSOLE_CONTROL_PERIOD_US / 1000u ||
        config.duration_ms > CONSOLE_CONTROL_MAX_DURATION_MS) {
        printf("%s: " POSITION_SINE_USAGE "\n", console_text(state, "用法", "usage"));
        return -1;
    }
    motor = console_motor_by_index(state, index, &slot);
    if (motor == NULL) {
        printf("%s: %02u\n", console_text(state, "未知的电机序号", "unknown motor index"), index);
        return -1;
    }
    if (console_load_closed_loop_defaults(state, motor, &config) != 0) {
        return -1;
    }
    config.sine_rate_rad_s = 2.0 * M_PI * frequency_hz;
    config.gains.position_set = true;
    config.gains.velocity_set = true;
    return console_run_motor_control(state, motor, slot, &config);
}

static int console_stand_sine(flash_state *state, int argc, char **argv)
{
    const unsigned int period_ms = 10u;
    unsigned int duration_ms = 10000u;
    float amplitude = 0.1f;
    float frequency = 0.05f;
    size_t selected = 0u;
    size_t failed = 0u;
    unsigned int sent = 0u;
    uint64_t start_us;
    uint64_t end_us;
    bool old_monitor;
    bool old_input;

    if (argc > 4 || (argc >= 2 && parse_float_arg(argv[1], &amplitude) != 0) ||
        (argc >= 3 && parse_float_arg(argv[2], &frequency) != 0) ||
        (argc >= 4 && parse_uint_arg(argv[3], &duration_ms) != 0)) {
        printf("%s: stand_sine [amplitude] [freq_hz] [duration_ms]\n",
               console_text(state, "用法", "usage"));
        return -1;
    }
    if (console_require_power(state) != 0) {
        return -1;
    }
    for (size_t i = 0u; i < state->config.entry_count; i++) {
        const motor_map_entry *motor = &state->config.entries[i];
        const bxi_motor_limits *limits = limits_for_entry(state, motor);

        if (!state->motors[i].online || !motor_ready_for_control(&state->motors[i]) ||
            limits->p_min >= 0.0f) {
            continue;
        }
        if (amplitude <= 0.0f || amplitude > limits->p_max ||
            amplitude > -limits->p_min ||
            amplitude * 2.0f * 3.14159265358979323846f * frequency > limits->v_max) {
            printf("[motor%02u]: sine range invalid amplitude=%g position=[%g,%g] velocity=[%g,%g]\n",
                   motor->index, amplitude, limits->p_min, limits->p_max,
                   limits->v_min, limits->v_max);
            failed++;
            continue;
        }
        selected++;
    }
    if (!isfinite(amplitude) || !isfinite(frequency) || amplitude <= 0.0f ||
        frequency <= 0.0f || frequency > 2.0f || duration_ms == 0u ||
        duration_ms > 600000u || selected == 0u) {
        printf("stand_sine: no valid enabled joints or invalid parameters\n");
        return -1;
    }

    printf("stand_sine: start total=%zu amplitude=%g freq_hz=%g duration_ms=%u period_ms=%u\n",
           selected, amplitude, frequency, duration_ms, period_ms);
    old_monitor = state->show_can_output;
    old_input = state->show_motor_input;
    state->show_can_output = false;
    state->show_motor_input = false;
    start_us = time_us();
    end_us = start_us + (uint64_t)duration_ms * 1000ULL;
    while (!stop_requested && time_us() < end_us) {
        uint64_t now = time_us();
        float phase = (float)(now - start_us) / 1000000.0f * frequency *
                      6.2831853071795864769f;
        float position = amplitude * sinf(phase);
        float velocity = amplitude * frequency *
                         6.2831853071795864769f * cosf(phase);

        for (size_t i = 0u; i < state->config.entry_count; i++) {
            const motor_map_entry *motor = &state->config.entries[i];
            const bxi_motor_limits *limits = limits_for_entry(state, motor);
            float kp;
            float kd;

            if (!state->motors[i].online || !motor_ready_for_control(&state->motors[i]) ||
                limits->p_min >= 0.0f) {
                continue;
            }
            console_home_gains_for_motor(state, motor, &kp, &kd);
            console_use_motor(state, motor);
            console_expect_reply(state, motor->bus);
            if (send_debug_mit(state, position, velocity, kp, kd, 0.0f) != 0) {
                failed++;
            }
            sent++;
        }
        sleep_ms(period_ms);
    }
    state->show_can_output = old_monitor;
    state->show_motor_input = old_input;
    printf("stand_sine: done total=%zu sent=%u failed=%zu%s\n",
           selected, sent, failed, stop_requested ? " interrupted" : "");
    return failed == 0u && !stop_requested ? 0 : -1;
}

static int console_move_zero(flash_state *state)
{
    unsigned int old_bus = state->bus;
    unsigned int old_id = state->boot_id;
    const unsigned int period_ms = 10u;
    unsigned int steps;
    unsigned int step;
    unsigned int bus;
    size_t i;
    size_t selected = 0u;
    size_t failed = 0u;
    bool old_monitor = state->show_can_output;
    bool send_failed[MOTOR_MAP_MAX];
    uint64_t pending_before[CANFD_DEVICE_NUM];

    if (console_require_power(state) != 0) {
        return -1;
    }
    memset(send_failed, 0, sizeof(send_failed));
    for (i = 0u; i < state->config.entry_count; i++) {
        if (state->motors[i].online && motor_ready_for_control(&state->motors[i])) {
            selected++;
        }
    }
    printf("stand_up: start total=%zu duration_ms=%u\n",
           selected, state->config.home_soft_start_ms);
    if (selected == 0u) {
        printf("stand_up: no online and enabled motors\n");
        return -1;
    }
    steps = state->config.home_soft_start_ms / period_ms;
    if (steps == 0u) {
        steps = 1u;
    }
    if (old_monitor) {
        state->show_can_output = false;
    }
    for (bus = 0u; bus < CANFD_DEVICE_NUM; bus++) {
        pending_before[bus] = state->can_stats[bus].outstanding_replies;
    }
    for (step = 1u; step <= steps && !stop_requested; step++) {
        for (i = 0u; i < state->config.entry_count; i++) {
            const motor_map_entry *m = &state->config.entries[i];
            float target_kp;
            float kd;
            float kp;

            if (!state->motors[i].online || !motor_ready_for_control(&state->motors[i])) {
                continue;
            }

            console_home_gains_for_motor(state, m, &target_kp, &kd);
            kp = target_kp * (float)step / (float)steps;
            console_use_motor(state, m);
            console_expect_reply(state, m->bus);
            if (send_debug_mit(state, 0.0f, 0.0f, kp, kd, 0.0f) != 0) {
                send_failed[i] = true;
            }
        }
        sleep_ms(period_ms);
    }
    sleep_ms(100u);
    for (bus = 0u; bus < CANFD_DEVICE_NUM; bus++) {
        uint64_t pending = state->can_stats[bus].outstanding_replies;

        if (pending > pending_before[bus]) {
            uint64_t lost = pending - pending_before[bus];

            state->can_stats[bus].reply_timeouts += lost;
            state->can_stats[bus].outstanding_replies -= lost;
            if (state->config.chinese_ui) {
                printf("[CAN 警告] bus=%u 在 stand_up 期间丢失 %llu 个回复\n",
                       bus, (unsigned long long)lost);
            } else {
                printf("[CAN WARNING] bus=%u lost %llu reply/replies during stand_up\n",
                       bus, (unsigned long long)lost);
            }
        }
    }
    state->bus = old_bus;
    state->boot_id = old_id;
    update_boot_ids(state);
    state->show_can_output = old_monitor;
    failed = 0u;
    for (i = 0u; i < state->config.entry_count; i++) {
        if (send_failed[i]) {
            const motor_map_entry *m = &state->config.entries[i];

            printf("[motor%02u]: failed bus=%u id=%u reason=send_error\n",
                   m->index, m->bus, m->id);
            failed++;
        }
    }
    if (stop_requested && failed == 0u) {
        failed = selected;
    }
    printf("stand_up: done total=%zu success=%zu failed=%zu%s\n",
           selected,
           selected - failed,
           failed,
           stop_requested ? " interrupted" : "");
    return failed == 0u && !stop_requested ? 0 : -1;
}

static void console_can_status(flash_state *state, bool reset)
{
    unsigned int bus;

    if (reset) {
        memset(state->can_stats, 0, sizeof(state->can_stats));
        printf("%s\n", console_text(state,
               "CAN 软件统计已清零", "CAN software statistics reset"));
        return;
    }
    printf("%s\n", console_text(state,
           "CAN 软件状态（公开驱动接口不提供硬件 TEC/REC/bus-off）：",
           "CAN software status (hardware TEC/REC/bus-off unavailable in public API):"));
    for (bus = 0u; bus < CANFD_DEVICE_NUM; bus++) {
        const can_bus_stats *s = &state->can_stats[bus];
        double tx_fail_rate = s->tx_packets == 0u ? 0.0 :
                              100.0 * (double)s->tx_failed / (double)s->tx_packets;
        uint64_t missing = s->expected_replies > s->received_replies ?
                           s->expected_replies - s->received_replies : 0u;
        double loss_rate = s->expected_replies == 0u ? 0.0 :
                           100.0 * (double)missing / (double)s->expected_replies;

        if (state->config.chinese_ui) {
            printf("  bus=%u 发送=%llu 发送失败=%llu (%.2f%%) 接收=%llu "
                   "期望回复=%llu 匹配回复=%llu 电机帧=%llu 等待中=%llu "
                   "命令超时=%llu 估算丢包率=%.2f%%\n",
                   bus,
                   (unsigned long long)s->tx_packets,
                   (unsigned long long)s->tx_failed,
                   tx_fail_rate,
                   (unsigned long long)s->rx_packets,
                   (unsigned long long)s->expected_replies,
                   (unsigned long long)s->received_replies,
                   (unsigned long long)s->decoded_motor_replies,
                   (unsigned long long)s->outstanding_replies,
                   (unsigned long long)s->reply_timeouts,
                   loss_rate);
        } else {
            printf("  bus=%u tx=%llu tx_failed=%llu (%.2f%%) rx=%llu "
                   "expected=%llu matched=%llu decoded_motor=%llu pending=%llu "
                   "command_timeouts=%llu estimated_loss=%.2f%%\n",
                   bus,
                   (unsigned long long)s->tx_packets,
                   (unsigned long long)s->tx_failed,
                   tx_fail_rate,
                   (unsigned long long)s->rx_packets,
                   (unsigned long long)s->expected_replies,
                   (unsigned long long)s->received_replies,
                   (unsigned long long)s->decoded_motor_replies,
                   (unsigned long long)s->outstanding_replies,
                   (unsigned long long)s->reply_timeouts,
                   loss_rate);
        }
    }
}

static bool console_any_enabled(const flash_state *state)
{
    size_t i;

    for (i = 0u; i < state->config.entry_count; i++) {
        if (motor_may_be_enabled(&state->motors[i])) {
            return true;
        }
    }
    return false;
}

static const char *console_reg_command_name(unsigned int cmd)
{
    if (cmd == CAN_CMD_REG_READ) {
        return "reg_read";
    }
    if (cmd == CAN_CMD_REG_WRITE) {
        return "reg_write";
    }
    if (cmd == CAN_CMD_REG_SAVE) {
        return "reg_save";
    }
    if (cmd == CAN_CMD_REG_INFO) {
        return "reg_info";
    }
    return "reg";
}

static int console_wait_register_reply(flash_state *state,
                                       unsigned int frame_id,
                                       unsigned int wait_ms)
{
    uint64_t deadline = time_us() + (uint64_t)wait_ms * 1000ULL;

    while (!stop_requested && time_us() < deadline) {
        rx_can_frame frame;
        uint64_t now = time_us();
        unsigned int step_ms = 20u;

        if (deadline > now) {
            uint64_t remain_ms = (deadline - now) / 1000ULL;
            if (remain_ms < step_ms) {
                step_ms = (unsigned int)remain_ms;
            }
        }
        if (step_ms == 0u) {
            step_ms = 1u;
        }
        if (!frame_ring_pop(&state->frames, &frame, step_ms)) {
            continue;
        }
        if (!debug_frame_matches(state, &frame, frame_id, false)) {
            continue;
        }
        print_debug_frame(state, &frame);
        if (is_reg_cmd_id(frame.can_id) && frame.len >= 4u) {
            unsigned int status = reg_reply_status(data_to_u32(&frame.data[0]));

            return status == CAN_REG_STATUS_OK ? 0 : -3;
        }
        return -3;
    }
    if (!state->brief_register_output) {
        printf("no debug reply received in %u ms\n", wait_ms);
    }
    return 1;
}

static int console_reg_send_one(flash_state *state,
                                const motor_map_entry *motor,
                                unsigned int cmd,
                                unsigned int reg,
                                reg_value_type write_type,
                                const char *value_text,
                                unsigned int wait_ms)
{
    unsigned int frame_id;
    uint8_t data[8] = {0u};
    bool old_canfd;
    bool old_input;
    int ret;
    unsigned int tx_len = 4u;
    reg_value_type value_type = write_type;
    unsigned int value = 0u;

    if ((cmd == CAN_CMD_REG_READ || cmd == CAN_CMD_REG_WRITE) &&
        !reg_address_is_valid(reg)) {
        printf("[motor%02u]: failed bus=%u id=%u reason=invalid_reg_addr reg=0x%08x range=0x00..0xff\n",
               motor->index, motor->bus, motor->id, reg);
        return -2;
    }
    console_use_motor(state, motor);
    frame_id = (unsigned int)reg_frame_id(state, cmd);
    frame_ring_clear(&state->frames);
    old_canfd = state->debug_use_canfd;
    old_input = state->show_motor_input;
    state->debug_use_canfd = false;
    state->show_motor_input = false;
    if (cmd == CAN_CMD_REG_READ) {
        u32_to_data(reg & CAN_REG_REQUEST_ADDRESS_MASK, data);
        if (!state->brief_register_output) {
            printf("%s index=%02u bus=%u id=%u reg=0x%08x\n",
                   console_text(state, "读取寄存器", "reading register"),
                   motor->index, motor->bus, motor->id, reg);
        }
    } else if (cmd == CAN_CMD_REG_WRITE) {
        if (console_parse_register_value_arg(value_type, value_text, &value) != 0) {
            printf("[motor%02u]: failed bus=%u id=%u reason=invalid_value type=%s\n",
                   motor->index, motor->bus, motor->id,
                   reg_value_type_name(value_type));
            state->debug_use_canfd = old_canfd;
            state->show_motor_input = old_input;
            return -2;
        }
        u32_to_data(reg_request_header(reg, value_type), &data[0]);
        u32_to_data(value, &data[4]);
        tx_len = 8u;
        if (!state->brief_register_output) {
            printf("%s index=%02u bus=%u id=%u reg=0x%08x type=%s value=0x%08x\n",
                   console_text(state, "写入寄存器", "writing register"),
                   motor->index, motor->bus, motor->id, reg,
                   reg_value_type_name(value_type), value);
        }
    } else if (cmd == CAN_CMD_REG_SAVE) {
        tx_len = 0u;
        if (!state->brief_register_output) {
            printf("%s index=%02u bus=%u id=%u\n",
                   console_text(state, "保存寄存器配置", "saving register config"),
                   motor->index, motor->bus, motor->id);
        }
    } else if (cmd == CAN_CMD_REG_INFO) {
        tx_len = 0u;
        if (!state->brief_register_output) {
            printf("%s index=%02u bus=%u id=%u\n",
                   console_text(state, "读取寄存器信息", "reading register info"),
                   motor->index, motor->bus, motor->id);
        }
    } else {
        state->debug_use_canfd = old_canfd;
        state->show_motor_input = old_input;
        return -1;
    }
    console_print_motor_tx_frame(motor, "reg", motor->bus, frame_id, tx_len, 0u, data);
    state->pending_register_valid = (cmd == CAN_CMD_REG_READ || cmd == CAN_CMD_REG_WRITE);
    state->pending_register_addr = reg & CAN_REG_REQUEST_ADDRESS_MASK;
    ret = send_debug_packet(state, frame_id, data, tx_len);
    state->debug_use_canfd = old_canfd;
    state->show_motor_input = old_input;

    if (ret == 0) {
        ret = console_wait_register_reply(state, frame_id, wait_ms);
        state->pending_register_valid = false;
        if (ret != 0) {
            if (ret == -3) {
                return ret;
            }
            printf("%s\n", console_text(state,
                   "提示：底层电机固件在 mit_mode=1 时会把 CAN 帧交给 MIT 回调，"
                   "不会处理 0x17/0x18/0x19 配置寄存器命令；需要固件支持或切换 mit_mode 后才会回复。",
                   "hint: motor firmware routes CAN frames to the MIT callback when mit_mode=1, "
                   "so 0x17/0x18/0x19 config register commands are not handled; firmware support "
                   "or switching mit_mode is required."));
        }
    } else {
        state->pending_register_valid = false;
    }
    return ret;
}

static int console_reg_command_all(flash_state *state,
                                   unsigned int cmd,
                                   unsigned int reg,
                                   reg_value_type write_type,
                                   const char *value_text,
                                   unsigned int wait_ms)
{
    flash_plan_config plan;
    unsigned int old_bus = state->bus;
    unsigned int old_id = state->boot_id;
    bool old_monitor = state->show_can_output;
    bool old_input = state->show_motor_input;
    bool old_brief_register_output = state->brief_register_output;
    int ret;
    size_t i;
    size_t succeeded = 0u;
    size_t failed = 0u;

    if (load_flash_plan_config(DEFAULT_FLASH_PLAN, &plan) != 0) {
        return -1;
    }

    state->show_can_output = false;
    state->show_motor_input = false;
    state->brief_register_output = true;
    printf("%s: start plan=%s total=%zu\n",
           console_reg_command_name(cmd), DEFAULT_FLASH_PLAN, plan.target_count);
    for (i = 0u; i < plan.target_count && !stop_requested; i++) {
        const flash_plan_target *target = &plan.targets[i];
        const motor_map_entry *motor;
        motor_map_entry temporary_motor;

        motor = console_motor_by_bus_id(state, target->bus, target->id, NULL);
        if (motor == NULL) {
            memset(&temporary_motor, 0, sizeof(temporary_motor));
            temporary_motor.index = target->index;
            temporary_motor.bus = target->bus;
            temporary_motor.id = target->id;
            temporary_motor.line_no = target->line_no;
            strncpy(temporary_motor.type, target->version,
                    sizeof(temporary_motor.type) - 1u);
            motor = &temporary_motor;
        }

        ret = console_reg_send_one(state, motor, cmd, reg, write_type, value_text, wait_ms);
        if (ret == 0) {
            succeeded++;
        } else {
            if (ret != -2 && ret != -3) {
                printf("[motor%02u]: failed bus=%u id=%u reason=no_reply\n",
                       motor->index, motor->bus, motor->id);
            }
            failed++;
        }
    }
    state->show_can_output = old_monitor;
    state->show_motor_input = old_input;
    state->brief_register_output = old_brief_register_output;
    state->bus = old_bus;
    set_target_id(state, old_id);

    printf("%s: done total=%zu success=%zu failed=%zu%s\n",
           console_reg_command_name(cmd), plan.target_count, succeeded, failed,
           stop_requested ? console_text(state, " interrupted", " interrupted") : "");
    return failed == 0u && succeeded == plan.target_count ? 0 : -1;
}

static int console_parse_register_value_arg(reg_value_type type,
                                            const char *text,
                                            unsigned int *raw_value)
{
    if (raw_value == NULL || text == NULL) {
        return -1;
    }

    if (type == REG_VALUE_FLOAT) {
        float parsed;

        if (parse_float_arg(text, &parsed) != 0) {
            return -1;
        }
        memcpy(raw_value, &parsed, sizeof(parsed));
        return 0;
    }
    if (type == REG_VALUE_BOOL) {
        bool parsed;

        if (parse_on_off(text, &parsed) != 0) {
            return -1;
        }
        *raw_value = parsed ? 1u : 0u;
        return 0;
    }
    if (type == REG_VALUE_VERSION) {
        const char *dot = strchr(text, '.');

        if (dot != NULL) {
            unsigned int major;
            unsigned int minor;
            char major_text[16];
            char minor_text[16];
            size_t major_len = (size_t)(dot - text);
            size_t minor_len = strlen(dot + 1);

            if (major_len == 0u || major_len >= sizeof(major_text) ||
                minor_len == 0u || minor_len >= sizeof(minor_text)) {
                return -1;
            }
            memcpy(major_text, text, major_len);
            major_text[major_len] = '\0';
            memcpy(minor_text, dot + 1, minor_len + 1u);
            if (parse_uint_arg(major_text, &major) != 0 ||
                parse_uint_arg(minor_text, &minor) != 0 ||
                major > 0xffu || minor > 0xffu) {
                return -1;
            }
            *raw_value = ((major & 0xffu) << 8) | (minor & 0xffu);
            return 0;
        }
    }
    return parse_uint_arg(text, raw_value);
}

static int console_parse_register_type_arg(const char *text,
                                           reg_value_type *type)
{
    return parse_reg_value_type_arg(text, type);
}

static int console_reg_command(flash_state *state, int argc, char **argv, unsigned int cmd)
{
    unsigned int index;
    unsigned int reg = 0u;
    unsigned int wait_ms = 1000u;
    const char *value_text = NULL;
    reg_value_type write_type = REG_VALUE_UNKNOWN;
    unsigned int old_bus;
    unsigned int old_id;
    bool old_brief_register_output;
    size_t slot;
    const motor_map_entry *motor;
    int ret;
    bool all_targets = false;

    if (cmd == CAN_CMD_REG_READ) {
        if (argc < 3 || argc > 4 ||
            parse_uint_arg(argv[2], &reg) != 0 ||
            (argc == 4 && parse_uint_arg(argv[3], &wait_ms) != 0)) {
            printf("%s: reg_read <index00|all> <reg_index> [wait_ms]\n",
                   console_text(state, "用法", "usage"));
            return -1;
        }
    } else if (cmd == CAN_CMD_REG_WRITE) {
        if (argc < 5 || argc > 6 ||
            parse_uint_arg(argv[2], &reg) != 0 ||
            console_parse_register_type_arg(argv[3], &write_type) != 0 ||
            (argc == 6 && parse_uint_arg(argv[5], &wait_ms) != 0)) {
            printf("%s: reg_write <index00|all> <reg_index> <type> <value> [wait_ms]\n",
                   console_text(state, "用法", "usage"));
            printf("type: int|bool|float|uint|version 或 0..4\n");
            return -1;
        }
        value_text = argv[4];
    } else if (cmd == CAN_CMD_REG_SAVE || cmd == CAN_CMD_REG_INFO) {
        if (argc < 2 || argc > 3 ||
            (argc == 3 && parse_uint_arg(argv[2], &wait_ms) != 0)) {
            if (cmd == CAN_CMD_REG_SAVE) {
                printf("%s: reg_save <index00|all> [wait_ms]\n",
                       console_text(state, "用法", "usage"));
            } else {
                printf("%s: reg_info <index00|all> [wait_ms]\n",
                       console_text(state, "用法", "usage"));
            }
            return -1;
        }
    } else {
        return -1;
    }
    if (strcmp(argv[1], "all") == 0) {
        all_targets = true;
    } else if (console_parse_index_arg(argv[1], &index) != 0) {
        printf("%s: %s\n",
               console_text(state, "无效的电机序号，使用 00..99 或 all",
                            "invalid motor index, use 00..99 or all"),
               argv[1]);
        return -1;
    }

    if (console_require_power(state) != 0) {
        return -1;
    }
    if ((cmd == CAN_CMD_REG_WRITE || cmd == CAN_CMD_REG_SAVE) &&
        console_any_enabled(state)) {
        printf("%s\n", console_text(state,
               "寄存器写入/保存被拒绝：存在已知使能电机，请先失能",
               "register write/save refused: disable known enabled motors first"));
        return -1;
    }
    if (all_targets) {
        return console_reg_command_all(state, cmd, reg, write_type, value_text, wait_ms);
    }

    motor = console_motor_by_index(state, index, &slot);
    if (motor == NULL) {
        printf("%s: %02u\n",
               console_text(state, "未知的电机序号", "unknown motor index"),
               index);
        return -1;
    }

    old_bus = state->bus;
    old_id = state->boot_id;
    old_brief_register_output = state->brief_register_output;
    state->brief_register_output = true;
    printf("%s: start total=1 index=%02u bus=%u id=%u\n",
           console_reg_command_name(cmd), motor->index, motor->bus, motor->id);
    ret = console_reg_send_one(state, motor, cmd, reg, write_type, value_text, wait_ms);
    if (ret != 0 && ret != -2 && ret != -3) {
        printf("[motor%02u]: failed bus=%u id=%u reason=no_reply\n",
               motor->index, motor->bus, motor->id);
    }
    printf("%s: done total=1 success=%u failed=%u\n",
           console_reg_command_name(cmd), ret == 0 ? 1u : 0u, ret == 0 ? 0u : 1u);
    state->brief_register_output = old_brief_register_output;
    state->bus = old_bus;
    set_target_id(state, old_id);
    (void)slot;
    return ret;
}
