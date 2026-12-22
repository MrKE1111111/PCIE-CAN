#include "console_rt.h"

#include <errno.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(value) do { if (!(value)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #value); exit(1); \
} } while (0)

static void clear_options(void)
{
    unsetenv("BXI_PCI_RX_CPU");
    unsetenv("BXI_HW_CONTROL_CPU");
    unsetenv("BXI_HW_CONTROL_RT_PRIO");
    unsetenv("BXI_HW_MLOCK");
}

static void test_config(void)
{
    console_rt_config config;
    char error[192];
    const struct { const char *name; const char *value; } bad[] = {
        {"BXI_PCI_RX_CPU", "oops"}, {"BXI_PCI_RX_CPU", "-2"},
        {"BXI_HW_CONTROL_CPU", "7garbage"}, {"BXI_HW_CONTROL_CPU", "9999999999999999999999"},
        {"BXI_HW_CONTROL_RT_PRIO", "1000"}, {"BXI_HW_CONTROL_RT_PRIO", "-1"},
        {"BXI_HW_MLOCK", "2"}, {"BXI_HW_MLOCK", "true"}
    };
    clear_options();
    CHECK(console_rt_config_read(&config, error, sizeof error) == 0);
    CHECK(config.pci_cpu == -1 && config.control_cpu == -1 && !config.priority && !config.lock_memory);
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        clear_options();
        CHECK(setenv(bad[i].name, bad[i].value, 1) == 0);
        CHECK(console_rt_config_read(&config, error, sizeof error) == EINVAL);
        CHECK(strstr(error, bad[i].name));
    }
    clear_options();
    setenv("BXI_HW_CONTROL_RT_PRIO", "10", 1);
    CHECK(console_rt_config_read(&config, error, sizeof error) == EINVAL);
    CHECK(strstr(error, "BXI_HW_CONTROL_CPU"));
    setenv("BXI_HW_CONTROL_CPU", "0", 1);
    setenv("BXI_PCI_RX_CPU", "2", 1);
    setenv("BXI_HW_MLOCK", "1", 1);
    CHECK(console_rt_config_read(&config, error, sizeof error) == 0);
    CHECK(config.control_cpu == 0 && config.pci_cpu == 2 && config.priority == 10 && config.lock_memory);
    clear_options();
}

static void test_probe_keeps_parent_unchanged(void)
{
    console_rt_config config = {-1, -1, 0, false};
    console_rt_thread_status status;
    char error[192], name_before[16], name_after[16];
    cpu_set_t before, after;
    int policy_before, policy_after;
    struct sched_param priority_before, priority_after;
    CHECK(pthread_getaffinity_np(pthread_self(), sizeof before, &before) == 0);
    CHECK(pthread_getschedparam(pthread_self(), &policy_before, &priority_before) == 0);
    CHECK(pthread_getname_np(pthread_self(), name_before, sizeof name_before) == 0);
    CHECK(console_rt_probe(&config, &status, error, sizeof error) == 0);
    CHECK(status.ready && status.tid > 0 && status.policy == policy_before);
    CHECK(!status.memory_locked);
    for (int cpu = 0; cpu < CPU_SETSIZE; cpu++) {
        if (CPU_ISSET(cpu, &before)) { config.control_cpu = cpu; break; }
    }
    CHECK(config.control_cpu >= 0);
    CHECK(console_rt_probe(&config, &status, error, sizeof error) == 0);
    CHECK(status.ready && status.affinity_cpu == config.control_cpu && status.cpu == config.control_cpu);
    CHECK(pthread_getaffinity_np(pthread_self(), sizeof after, &after) == 0);
    CHECK(CPU_EQUAL(&before, &after));
    CHECK(pthread_getschedparam(pthread_self(), &policy_after, &priority_after) == 0);
    CHECK(policy_after == policy_before && priority_before.sched_priority == priority_after.sched_priority);
    CHECK(pthread_getname_np(pthread_self(), name_after, sizeof name_after) == 0);
    CHECK(!strcmp(name_before, name_after));
    /* Invalid affinity is rejected before the disposable worker starts. */
    config.control_cpu = CPU_SETSIZE;
    CHECK(console_rt_probe(&config, &status, error, sizeof error) == EINVAL);
    CHECK(strstr(error, "CPU range"));
}

int main(void)
{
    pthread_mutex_t mutex;
    test_config();
    test_probe_keeps_parent_unchanged();
    CHECK(console_rt_mutex_init(&mutex) == 0);
    CHECK(pthread_mutex_lock(&mutex) == 0);
    CHECK(pthread_mutex_unlock(&mutex) == 0);
    CHECK(pthread_mutex_destroy(&mutex) == 0);
    puts("console_rt: strict options, isolated probe affinity, unchanged parent, PI mutex passed; no hardware");
    return 0;
}
