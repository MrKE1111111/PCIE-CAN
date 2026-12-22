#ifndef BXI_ARM_DYNAMICS_H
#define BXI_ARM_DYNAMICS_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct arm_dynamics arm_dynamics_t;

int arm_dynamics_create(arm_dynamics_t **out,
                        const char *urdf_path,
                        const char *const joint_names[7],
                        char *error,
                        size_t error_size);

int arm_dynamics_compute_gravity(arm_dynamics_t *dynamics,
                                 const double q[7],
                                 double tau_gravity[7],
                                 char *error,
                                 size_t error_size);

void arm_dynamics_destroy(arm_dynamics_t *dynamics);

#ifdef __cplusplus
}
#endif

#endif
