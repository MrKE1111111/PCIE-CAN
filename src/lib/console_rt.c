#include "console_rt.h"

#include <errno.h>
#include <limits.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

static int rt_error(char *text, size_t capacity, const char *operation, int code)
{
    if (text && capacity) snprintf(text, capacity, "%s: %s", operation, strerror(code));
    return code;
}

static int rt_env_integer(const char *name, long minimum, long maximum, int fallback,
                           int *result, char *error, size_t capacity)
{
    const char *text = getenv(name);
    char *end;
    long value;
    if (!text || !*text) { *result = fallback; return 0; }
    errno = 0;
    value = strtol(text, &end, 10);
    if (errno || text == end || *end || value < minimum || value > maximum) {
        if (error && capacity) snprintf(error, capacity, "%s must be an integer in [%ld, %ld]",
                                        name, minimum, maximum);
        return EINVAL;
    }
    *result = (int)value;
    return 0;
}

int console_rt_config_read(console_rt_config *config, char *error, size_t capacity)
{
    console_rt_config candidate = {-1, -1, 0, false};
    int memory = 0;
    int result;
    if (!config) return rt_error(error, capacity, "RT configuration", EINVAL);
    if (error && capacity) error[0] = '\0';
    result = rt_env_integer("BXI_PCI_RX_CPU", -1, CPU_SETSIZE - 1, -1,
                            &candidate.pci_cpu, error, capacity);
    if (!result) result = rt_env_integer("BXI_HW_CONTROL_CPU", -1, CPU_SETSIZE - 1, -1,
                                         &candidate.control_cpu, error, capacity);
    if (!result) result = rt_env_integer("BXI_HW_CONTROL_RT_PRIO", 0,
                                         sched_get_priority_max(SCHED_FIFO), 0,
                                         &candidate.priority, error, capacity);
    if (!result) result = rt_env_integer("BXI_HW_MLOCK", 0, 1, 0, &memory, error, capacity);
    if (result) return result;
    if (candidate.priority && candidate.control_cpu < 0) {
        if (error && capacity) snprintf(error, capacity,
            "BXI_HW_CONTROL_CPU must select a CPU before enabling SCHED_FIFO");
        return EINVAL;
    }
    candidate.lock_memory = memory != 0;
    *config = candidate;
    return 0;
}

static int rt_validate_cpu(int cpu, char *error, size_t capacity)
{
    char path[128];
    char operation[128];
    FILE *input;
    int online;
    if (cpu == -1) return 0;
    if (cpu < 0 || cpu >= CPU_SETSIZE) return rt_error(error, capacity, "CPU range", EINVAL);
    snprintf(operation, sizeof operation, "CPU %d is unavailable", cpu);
    snprintf(path, sizeof path, "/sys/devices/system/cpu/cpu%d", cpu);
    if (access(path, F_OK)) return rt_error(error, capacity, operation, errno);
    snprintf(path, sizeof path, "/sys/devices/system/cpu/cpu%d/online", cpu);
    input = fopen(path, "r");
    if (!input) {
        /* CPU 0 and non-hotpluggable CPUs may have no online attribute. */
        return errno == ENOENT ? 0 : rt_error(error, capacity, operation, errno);
    }
    int scanned = fscanf(input, "%d", &online);
    fclose(input);
    if (scanned != 1 || online != 1) return rt_error(error, capacity, operation, ENODEV);
    return 0;
}

int console_rt_mutex_init(pthread_mutex_t *mutex)
{
    pthread_mutexattr_t attributes;
    int result = pthread_mutexattr_init(&attributes);
    if (result) return result;
    result = pthread_mutexattr_setprotocol(&attributes, PTHREAD_PRIO_INHERIT);
    if (!result) result = pthread_mutex_init(mutex, &attributes);
    pthread_mutexattr_destroy(&attributes);
    return result;
}

int console_rt_prepare_process(const console_rt_config *config, char *error, size_t capacity)
{
    int result;
    if (!config) return rt_error(error, capacity, "RT configuration", EINVAL);
    result = rt_validate_cpu(config->pci_cpu, error, capacity);
    if (!result) result = rt_validate_cpu(config->control_cpu, error, capacity);
    if (result) return result;
    if (config->lock_memory && mlockall(MCL_CURRENT | MCL_FUTURE))
        return rt_error(error, capacity, "mlockall(MCL_CURRENT|MCL_FUTURE)", errno);
    return 0;
}

/* Volatile page writes survive optimization; memset on a cast pointer need not. */
static void rt_prefault_stack(void)
{
    volatile unsigned char pages[32 * 1024];
    for (size_t i = 0; i < sizeof pages; i += 4096) pages[i] = 0;
    pages[sizeof pages - 1] = 0;
}

int console_rt_apply_thread(const console_rt_config *config, console_rt_thread_status *status,
                            char *error, size_t capacity)
{
    cpu_set_t desired, actual;
    struct sched_param parameters;
    int policy;
    int result;
    if (!config || !status) return rt_error(error, capacity, "RT thread arguments", EINVAL);
    memset(status, 0, sizeof *status);
    status->cpu = status->affinity_cpu = -1;
    if (error && capacity) error[0] = '\0';
    /* Name and affinity are configured while the thread still inherits TS. */
    result = pthread_setname_np(pthread_self(), "motor-ctrl-1khz");
    if (result) return rt_error(error, capacity, "pthread_setname_np", result);
    if (config->lock_memory) rt_prefault_stack();
    if (config->control_cpu >= 0) {
        if (config->control_cpu >= CPU_SETSIZE)
            return rt_error(error, capacity, "control CPU range", EINVAL);
        CPU_ZERO(&desired);
        CPU_SET(config->control_cpu, &desired);
        result = pthread_setaffinity_np(pthread_self(), sizeof desired, &desired);
        if (result) return rt_error(error, capacity, "pthread_setaffinity_np", result);
    }
    CPU_ZERO(&actual);
    result = pthread_getaffinity_np(pthread_self(), sizeof actual, &actual);
    if (result) return rt_error(error, capacity, "pthread_getaffinity_np", result);
    if (config->control_cpu >= 0 &&
        (CPU_COUNT(&actual) != 1 || !CPU_ISSET(config->control_cpu, &actual)))
        return rt_error(error, capacity, "control CPU affinity verification", EINVAL);
    if (config->priority) {
        if (config->control_cpu < 0)
            return rt_error(error, capacity, "SCHED_FIFO requires a bound CPU", EINVAL);
        parameters.sched_priority = config->priority;
        result = pthread_setschedparam(pthread_self(), SCHED_FIFO, &parameters);
        if (result) return rt_error(error, capacity, "pthread_setschedparam(SCHED_FIFO)", result);
    }
    result = pthread_getschedparam(pthread_self(), &policy, &parameters);
    if (result) return rt_error(error, capacity, "pthread_getschedparam", result);
    if (config->priority && (policy != SCHED_FIFO || parameters.sched_priority != config->priority))
        return rt_error(error, capacity, "SCHED_FIFO verification", EINVAL);
    status->tid = syscall(SYS_gettid);
    status->cpu = sched_getcpu();
    if (CPU_COUNT(&actual) == 1) {
        for (int i = 0; i < CPU_SETSIZE; i++) if (CPU_ISSET(i, &actual)) status->affinity_cpu = i;
    }
    status->policy = policy;
    status->priority = parameters.sched_priority;
    status->memory_locked = config->lock_memory;
    status->ready = true;
    return 0;
}

typedef struct {
    const console_rt_config *config;
    console_rt_thread_status *status;
    char *error;
    size_t capacity;
    int result;
} rt_probe_context;

static void *rt_probe_worker(void *argument)
{
    rt_probe_context *context = argument;
    context->result = console_rt_apply_thread(context->config, context->status,
                                             context->error, context->capacity);
    return NULL;
}

int console_rt_probe(const console_rt_config *config, console_rt_thread_status *status,
                     char *error, size_t capacity)
{
    pthread_t thread;
    int result = console_rt_prepare_process(config, error, capacity);
    if (result) return result;
    rt_probe_context context = {config, status, error, capacity, 0};
    result = pthread_create(&thread, NULL, rt_probe_worker, &context);
    if (result) return rt_error(error, capacity, "RT probe pthread_create", result);
    result = pthread_join(thread, NULL);
    if (result) return rt_error(error, capacity, "RT probe pthread_join", result);
    return context.result;
}

const char *console_rt_policy_name(int policy)
{
    switch (policy) {
    case SCHED_OTHER: return "OTHER";
    case SCHED_FIFO: return "FIFO";
    case SCHED_RR: return "RR";
    default: return "other-policy";
    }
}

void console_rt_print_config(const console_rt_config *config)
{
    printf("rt_config: pci_cpu=%d control_cpu=%d priority=%d mlock=%s "
           "(-1/0 preserve inherited CPU/scheduling)\n",
           config->pci_cpu, config->control_cpu, config->priority,
           config->lock_memory ? "on" : "off");
}

void console_rt_print_status(const console_rt_thread_status *status)
{
    printf("joint_rt: ready=%u tid=%ld affinity_cpu=%d startup_cpu=%d policy=%s "
           "priority=%d mlock=%s\n", status->ready, status->tid, status->affinity_cpu,
           status->cpu, console_rt_policy_name(status->policy), status->priority,
           status->memory_locked ? "on" : "off");
}
