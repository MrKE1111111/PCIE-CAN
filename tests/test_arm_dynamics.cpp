#include "arm_dynamics.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#ifndef ELF3_URDF
#define ELF3_URDF "models/elf3.urdf"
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
    const char *urdf = argc > 1 ? argv[1] : ELF3_URDF;
    const char *const model_joints[29] = {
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
    const char *const controlled_joints[ARM_DYNAMICS_CONTROLLED_JOINTS] = {
        "l_shoulder_y_joint", "l_shoulder_x_joint", "l_shoulder_z_joint",
        "l_elbow_y_joint", "l_wrist_x_joint", "l_wrist_y_joint",
        "l_wrist_z_joint",
    };
    arm_dynamics_t *dynamics = nullptr;
    char error[256] = {0};
    const double q[29] = {0.0};
    double tau[ARM_DYNAMICS_CONTROLLED_JOINTS] = {0.0};
    double tcp_position[3] = {0.0};
    double tcp_rotation[9] = {0.0};
    double tcp_jacobian[ARM_DYNAMICS_TCP_JACOBIAN_DIM] = {0.0};
    double tau_force[ARM_DYNAMICS_CONTROLLED_JOINTS] = {0.0};
    double q_approach[ARM_DYNAMICS_CONTROLLED_JOINTS] = {0.0};

    require(arm_dynamics_create(&dynamics, urdf, model_joints, 29u,
                                controlled_joints, error, sizeof(error)) == 0,
            error[0] != '\0' ? error : "model creation failed");
    require(arm_dynamics_position_count(dynamics) == 29u,
            "full-model position count is not 29");
    require(arm_dynamics_compute_gravity(dynamics, q, 29u, tau, error,
                                         sizeof(error)) == 0,
            error[0] != '\0' ? error : "gravity computation failed");
    for (double value : tau) require(std::isfinite(value), "non-finite gravity torque");
    require(arm_dynamics_compute_tcp_pose(dynamics, q, 29u, tcp_position,
                                          tcp_rotation, error, sizeof(error)) == 0,
            error[0] != '\0' ? error : "TCP pose failed");
    require(arm_dynamics_compute_tcp_jacobian(dynamics, q, 29u, tcp_jacobian,
                                              error, sizeof(error)) == 0,
            error[0] != '\0' ? error : "TCP Jacobian failed");
    const double force[3] = {0.0, 0.0, -10.0};
    require(arm_dynamics_compute_tcp_force_torque(dynamics, q, 29u, force,
                                                  tau_force, error,
                                                  sizeof(error)) == 0,
            error[0] != '\0' ? error : "TCP force mapping failed");
    require(arm_dynamics_compute_vertical_approach(dynamics, q, 29u, 0.03,
                                                   q_approach, error,
                                                   sizeof(error)) == 0,
            error[0] != '\0' ? error : "approach IK failed");
    for (double value : tcp_position) require(std::isfinite(value), "non-finite TCP position");
    for (double value : tcp_rotation) require(std::isfinite(value), "non-finite TCP rotation");
    for (double value : tcp_jacobian) require(std::isfinite(value), "non-finite TCP Jacobian");
    for (double value : tau_force) require(std::isfinite(value), "non-finite TCP force torque");
    for (double value : q_approach) require(std::isfinite(value), "non-finite approach q");
    std::printf("arm_dynamics: ELF3 full-model left-arm gravity at q=0");
    for (double value : tau) std::printf(" %.9g", value);
    std::printf("\n");
    // Regression: measured left-arm posture, wrist offset included. Verify actual
    // FK displacement, not just convergence of the solver's internal residual.
    double pose[29] = {};
    const double arm[] = {-0.48505,0.37900,-0.17720,0.70592,2.85439,1.24189,-0.18482};
    for (int i = 0; i < 7; ++i) pose[15+i] = arm[i];
    require(!arm_dynamics_compute_tcp_pose(dynamics, pose, 29, tcp_position, tcp_rotation,
                                            error, sizeof error), error);
    require(!arm_dynamics_compute_tcp_jacobian(dynamics, pose, 29, tcp_jacobian,
                                                error, sizeof error), error);
    require(!arm_dynamics_compute_tcp_force_torque(dynamics, pose, 29, force, tau_force,
                                                   error, sizeof error), error);
    constexpr double h = 1e-6;
    double p[3], R[9];
    for (int i = 0; i < 7; ++i) {
        double pm[3];
        pose[15+i] = arm[i] - h;
        require(!arm_dynamics_compute_tcp_pose(dynamics, pose, 29, pm, R, error, sizeof error), error);
        pose[15+i] = arm[i] + h;
        require(!arm_dynamics_compute_tcp_pose(dynamics, pose, 29, p, R, error, sizeof error), error);
        pose[15+i] = arm[i];
        for (int k = 0; k < 3; ++k)
            require(std::abs((p[k]-pm[k])/(2*h) - tcp_jacobian[7*k+i]) < 1e-7, "TCP Jv vs FK");
        require(std::abs(tau_force[i] + 10*(p[2]-pm[2])/(2*h)) < 1e-6, "force vs FK");
    }
    require(!arm_dynamics_compute_vertical_approach(dynamics, pose, 29, 0.010,
                                                     q_approach, error, sizeof error), error);
    for (int i = 0; i < 7; ++i) pose[15+i] = q_approach[i];
    require(!arm_dynamics_compute_tcp_pose(dynamics, pose, 29, p, R, error, sizeof error), error);
    for (int i = 0; i < 3; ++i)
        require(std::abs(p[i]-tcp_position[i]-(i == 2 ? 0.010 : 0.0)) < 1e-5, "lift displacement");
    for (int i = 0; i < 9; ++i)
        require(std::abs(R[i]-tcp_rotation[i]) < 1e-4, "lift rotation");
    std::printf("TCP lift delta_mm = %.6f %.6f %.6f\n", 1000*(p[0]-tcp_position[0]),
                1000*(p[1]-tcp_position[1]), 1000*(p[2]-tcp_position[2]));
    arm_dynamics_destroy(dynamics);
    return 0;
}
