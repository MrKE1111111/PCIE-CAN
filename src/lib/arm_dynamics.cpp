#include "arm_dynamics.h"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Core>

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

struct arm_dynamics {
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    std::array<pinocchio::JointIndex, 7> joints{};
    std::array<int, 7> q_indices{};
    std::array<int, 7> v_indices{};
};

static void set_error(char *error, size_t error_size, const std::string &message)
{
    if (error == nullptr || error_size == 0u) return;
    std::snprintf(error, error_size, "%s", message.c_str());
}

static int validate_inputs(const char *urdf_path,
                           const char *const joint_names[7],
                           char *error,
                           size_t error_size)
{
    if (urdf_path == nullptr || urdf_path[0] == '\0') {
        set_error(error, error_size, "URDF path is empty");
        return -1;
    }
    if (joint_names == nullptr) {
        set_error(error, error_size, "joint name list is null");
        return -1;
    }
    for (size_t i = 0u; i < 7u; ++i) {
        if (joint_names[i] == nullptr || joint_names[i][0] == '\0') {
            set_error(error, error_size, "joint name is empty");
            return -1;
        }
    }
    return 0;
}

extern "C" int arm_dynamics_create(arm_dynamics_t **out,
                                    const char *urdf_path,
                                    const char *const joint_names[7],
                                    char *error,
                                    size_t error_size)
{
    if (out == nullptr) {
        set_error(error, error_size, "output pointer is null");
        return -1;
    }
    *out = nullptr;
    if (validate_inputs(urdf_path, joint_names, error, error_size) != 0) {
        return -1;
    }

    try {
        std::unique_ptr<arm_dynamics> candidate = std::make_unique<arm_dynamics>();
        pinocchio::urdf::buildModel(urdf_path, candidate->model);
        candidate->model.gravity.linear() << 0.0, 0.0, -9.81;
        candidate->data = std::make_unique<pinocchio::Data>(candidate->model);

        if (candidate->model.nq != 7 || candidate->model.nv != 7) {
            set_error(error, error_size, "ELF3 arm URDF must have 7 positions and 7 velocities");
            return -1;
        }

        for (size_t i = 0u; i < 7u; ++i) {
            const pinocchio::JointIndex joint = candidate->model.getJointId(joint_names[i]);
            if (joint == 0u ||
                joint >= static_cast<pinocchio::JointIndex>(candidate->model.njoints)) {
                set_error(error, error_size, std::string("joint not found: ") + joint_names[i]);
                return -1;
            }
            if (candidate->model.nqs[joint] != 1 || candidate->model.nvs[joint] != 1) {
                set_error(error, error_size, std::string("joint is not one-DoF: ") + joint_names[i]);
                return -1;
            }
            candidate->joints[i] = joint;
            candidate->q_indices[i] = candidate->model.idx_qs[joint];
            candidate->v_indices[i] = candidate->model.idx_vs[joint];
        }
        *out = candidate.release();
        return 0;
    } catch (const std::exception &exception) {
        set_error(error, error_size, exception.what());
        return -1;
    } catch (...) {
        set_error(error, error_size, "unknown Pinocchio initialization error");
        return -1;
    }
}

extern "C" int arm_dynamics_compute_gravity(arm_dynamics_t *dynamics,
                                             const double q[7],
                                             double tau_gravity[7],
                                             char *error,
                                             size_t error_size)
{
    if (dynamics == nullptr || q == nullptr || tau_gravity == nullptr) {
        set_error(error, error_size, "invalid gravity computation argument");
        return -1;
    }
    try {
        Eigen::VectorXd pin_q = Eigen::VectorXd::Zero(dynamics->model.nq);
        for (size_t i = 0u; i < 7u; ++i) {
            if (!std::isfinite(q[i])) {
                set_error(error, error_size, "non-finite joint position");
                return -1;
            }
            pin_q[dynamics->q_indices[i]] = q[i];
        }
        const Eigen::VectorXd &gravity = pinocchio::computeGeneralizedGravity(
            dynamics->model, *dynamics->data, pin_q);
        for (size_t i = 0u; i < 7u; ++i) {
            tau_gravity[i] = gravity[dynamics->v_indices[i]];
            if (!std::isfinite(tau_gravity[i])) {
                set_error(error, error_size, "non-finite gravity torque");
                return -1;
            }
        }
        return 0;
    } catch (const std::exception &exception) {
        set_error(error, error_size, exception.what());
        return -1;
    } catch (...) {
        set_error(error, error_size, "unknown Pinocchio gravity error");
        return -1;
    }
}

extern "C" void arm_dynamics_destroy(arm_dynamics_t *dynamics)
{
    delete dynamics;
}
