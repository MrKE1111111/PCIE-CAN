#include "arm_dynamics.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#ifndef ELF3_ARM_URDF
#define ELF3_ARM_URDF "models/elf3_arm_l.urdf"
#endif

static void require(bool condition, const char *message)
{
    if (!condition) {
        std::fprintf(stderr, "test_arm_dynamics: %s\n", message);
        std::exit(1);
    }
}

int main(int argc, char **argv)
{
    const char *urdf = argc > 1 ? argv[1] : ELF3_ARM_URDF;
    const char *const joints[7] = {
        "l_shoulder_y_joint", "l_shoulder_x_joint", "l_shoulder_z_joint",
        "l_elbow_y_joint", "l_wrist_x_joint", "l_wrist_y_joint",
        "l_wrist_z_joint",
    };
    arm_dynamics_t *dynamics = nullptr;
    char error[256] = {0};
    const double q[7] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tau[7] = {0.0};

    require(arm_dynamics_create(&dynamics, urdf, joints, error, sizeof(error)) == 0,
            error[0] != '\0' ? error : "model creation failed");
    require(arm_dynamics_compute_gravity(dynamics, q, tau, error, sizeof(error)) == 0,
            error[0] != '\0' ? error : "gravity computation failed");
    for (double value : tau) require(std::isfinite(value), "non-finite gravity torque");
    std::printf("arm_dynamics: ELF3 left arm gravity at q=0");
    for (double value : tau) std::printf(" %.9g", value);
    std::printf("\n");
    arm_dynamics_destroy(dynamics);
    return 0;
}
