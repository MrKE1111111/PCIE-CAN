#ifndef BXI_ARM_DYNAMICS_H
#define BXI_ARM_DYNAMICS_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ARM_DYNAMICS_CONTROLLED_JOINTS 7u
#define ARM_DYNAMICS_TCP_POSITION_DIM 3u
#define ARM_DYNAMICS_TCP_JACOBIAN_DIM (6u * ARM_DYNAMICS_CONTROLLED_JOINTS)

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

/* The ELF3 wrist contact point is the centre of the end-ring.  The offset is
 * kept in arm_dynamics.cpp so all callers use the same model definition. */
int arm_dynamics_compute_tcp_pose(
    arm_dynamics_t *dynamics,
    const double *q_model,
    size_t q_count,
    double position[ARM_DYNAMICS_TCP_POSITION_DIM],
    double rotation_row_major[9],
    char *error,
    size_t error_size);

/* Row order is [linear-x, linear-y, linear-z, angular-x, angular-y,
 * angular-z], expressed in the robot URDF base frame. */
int arm_dynamics_compute_tcp_jacobian(
    arm_dynamics_t *dynamics,
    const double *q_model,
    size_t q_count,
    double jacobian[ARM_DYNAMICS_TCP_JACOBIAN_DIM],
    char *error,
    size_t error_size);

int arm_dynamics_compute_tcp_force_torque(
    arm_dynamics_t *dynamics,
    const double *q_model,
    size_t q_count,
    const double force_xyz[ARM_DYNAMICS_TCP_POSITION_DIM],
    double tau_force[ARM_DYNAMICS_CONTROLLED_JOINTS],
    char *error,
    size_t error_size);

/* Solve a small Cartesian lift while preserving the taught TCP orientation.
 * q_approach contains the seven controlled joint positions in arm order. */
int arm_dynamics_compute_vertical_approach(
    arm_dynamics_t *dynamics,
    const double *q_model,
    size_t q_count,
    double lift_m,
    double q_approach[ARM_DYNAMICS_CONTROLLED_JOINTS],
    char *error,
    size_t error_size);

void arm_dynamics_destroy(arm_dynamics_t *dynamics);

#ifdef __cplusplus
}
#endif

#endif
