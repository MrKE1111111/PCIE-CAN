#ifndef CONSOLE_RT_H
#define CONSOLE_RT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>

/* All options are opt-in. CPU -1 and priority 0 preserve inherited settings. */
typedef struct {
    int pci_cpu;
    int control_cpu;
    int priority;
    bool lock_memory;
} console_rt_config;

typedef struct {
    bool ready;
    long tid;
    int cpu;
    int affinity_cpu; /* -1 means more than one CPU is permitted. */
    int policy;
    int priority;
    bool memory_locked;
} console_rt_thread_status;

typedef struct {
    uint64_t wake_late_us;
    uint64_t compute_us;
    uint64_t send_us;
} console_rt_timing;

int console_rt_config_read(console_rt_config *config, char *error, size_t capacity);
int console_rt_mutex_init(pthread_mutex_t *mutex);
/* Process-wide operation: call outside the periodic thread, before control. */
int console_rt_prepare_process(const console_rt_config *config, char *error, size_t capacity);
/* Apply before starting the 1 ms clock/feedback acquisition. No CAN access. */
int console_rt_apply_thread(const console_rt_config *config, console_rt_thread_status *status,
                            char *error, size_t capacity);
/* Runs the same setup in a disposable thread; never initializes PCI/CAN. */
int console_rt_probe(const console_rt_config *config, console_rt_thread_status *status,
                     char *error, size_t capacity);
const char *console_rt_policy_name(int policy);
void console_rt_print_config(const console_rt_config *config);
void console_rt_print_status(const console_rt_thread_status *status);

#endif
