#ifndef BXI_ARM_DYNAMICS_H
#define BXI_ARM_DYNAMICS_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ARM_DYNAMICS_CONTROLLED_JOINTS 7u

typedef struct arm_dynamics arm_dynamics_t;

/* Build a Pinocchio model from the complete robot URDF. model_joint_names must
 * list every one-DoF actuated joint in the same order as q_model. */
int arm_dynamics_create(arm_dynamics_t **out,
                        const char *urdf_path,
                        const char *const model_joint_names[],
                        size_t model_joint_count,
                        const char *const controlled_joint_names[
                            ARM_DYNAMICS_CONTROLLED_JOINTS],
                        char *error,
                        size_t error_size);

size_t arm_dynamics_position_count(const arm_dynamics_t *dynamics);

int arm_dynamics_compute_gravity(
    arm_dynamics_t *dynamics,
    const double *q_model,
    size_t q_count,
    double tau_gravity[ARM_DYNAMICS_CONTROLLED_JOINTS],
    char *error,
    size_t error_size);

void arm_dynamics_destroy(arm_dynamics_t *dynamics);

#ifdef __cplusplus
}
#endif

#endif
