#include "arm_dynamics.h"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Core>

#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

struct arm_dynamics {
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    std::vector<int> model_q_indices;
    std::array<int, ARM_DYNAMICS_CONTROLLED_JOINTS> controlled_v_indices{};
};

static void set_error(char *error, size_t error_size, const std::string &message)
{
    if (error == nullptr || error_size == 0u) return;
    std::snprintf(error, error_size, "%s", message.c_str());
}

static int validate_names(const char *const names[], size_t count,
                          const char *label, char *error, size_t error_size)
{
    if (names == nullptr || count == 0u) {
        set_error(error, error_size, std::string(label) + " list is empty");
        return -1;
    }
    for (size_t i = 0u; i < count; ++i) {
        if (names[i] == nullptr || names[i][0] == '\0') {
            set_error(error, error_size, std::string(label) + " name is empty");
            return -1;
        }
    }
    return 0;
}

extern "C" int arm_dynamics_create(
    arm_dynamics_t **out,
    const char *urdf_path,
    const char *const model_joint_names[],
    size_t model_joint_count,
    const char *const controlled_joint_names[ARM_DYNAMICS_CONTROLLED_JOINTS],
    char *error,
    size_t error_size)
{
    if (out == nullptr) {
        set_error(error, error_size, "output pointer is null");
        return -1;
    }
    *out = nullptr;
    if (urdf_path == nullptr || urdf_path[0] == '\0') {
        set_error(error, error_size, "URDF path is empty");
        return -1;
    }
    if (validate_names(model_joint_names, model_joint_count, "model joint",
                       error, error_size) != 0 ||
        validate_names(controlled_joint_names, ARM_DYNAMICS_CONTROLLED_JOINTS,
                       "controlled joint", error, error_size) != 0) {
        return -1;
    }

    try {
        std::unique_ptr<arm_dynamics> candidate =
            std::make_unique<arm_dynamics>();
        pinocchio::urdf::buildModel(urdf_path, candidate->model);
        candidate->model.gravity.linear() << 0.0, 0.0, -9.81;
        candidate->data = std::make_unique<pinocchio::Data>(candidate->model);

        if (static_cast<size_t>(candidate->model.nq) != model_joint_count ||
            static_cast<size_t>(candidate->model.nv) != model_joint_count) {
            set_error(error, error_size,
                      "URDF joint list count does not match model nq/nv");
            return -1;
        }
        candidate->model_q_indices.reserve(model_joint_count);
        for (size_t i = 0u; i < model_joint_count; ++i) {
            const pinocchio::JointIndex joint =
                candidate->model.getJointId(model_joint_names[i]);
            if (joint == 0u ||
                joint >= static_cast<pinocchio::JointIndex>(candidate->model.njoints)) {
                set_error(error, error_size,
                          std::string("model joint not found: ") +
                              model_joint_names[i]);
                return -1;
            }
            if (candidate->model.nqs[joint] != 1 ||
                candidate->model.nvs[joint] != 1) {
                set_error(error, error_size,
                          std::string("model joint is not one-DoF: ") +
                              model_joint_names[i]);
                return -1;
            }
            candidate->model_q_indices.push_back(candidate->model.idx_qs[joint]);
        }

        for (size_t i = 0u; i < ARM_DYNAMICS_CONTROLLED_JOINTS; ++i) {
            const pinocchio::JointIndex joint =
                candidate->model.getJointId(controlled_joint_names[i]);
            if (joint == 0u ||
                joint >= static_cast<pinocchio::JointIndex>(candidate->model.njoints)) {
                set_error(error, error_size,
                          std::string("controlled joint not found: ") +
                              controlled_joint_names[i]);
                return -1;
            }
            if (candidate->model.nqs[joint] != 1 ||
                candidate->model.nvs[joint] != 1) {
                set_error(error, error_size,
                          std::string("controlled joint is not one-DoF: ") +
                              controlled_joint_names[i]);
                return -1;
            }
            candidate->controlled_v_indices[i] = candidate->model.idx_vs[joint];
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

extern "C" size_t arm_dynamics_position_count(const arm_dynamics_t *dynamics)
{
    return dynamics == nullptr ? 0u : dynamics->model_q_indices.size();
}

extern "C" int arm_dynamics_compute_gravity(
    arm_dynamics_t *dynamics,
    const double *q_model,
    size_t q_count,
    double tau_gravity[ARM_DYNAMICS_CONTROLLED_JOINTS],
    char *error,
    size_t error_size)
{
    if (dynamics == nullptr || q_model == nullptr || tau_gravity == nullptr) {
        set_error(error, error_size, "invalid gravity computation argument");
        return -1;
    }
    if (q_count != dynamics->model_q_indices.size()) {
        set_error(error, error_size, "full-model position count is incorrect");
        return -1;
    }
    try {
        Eigen::VectorXd pin_q = Eigen::VectorXd::Zero(dynamics->model.nq);
        for (size_t i = 0u; i < q_count; ++i) {
            if (!std::isfinite(q_model[i])) {
                set_error(error, error_size, "non-finite full-model joint position");
                return -1;
            }
            pin_q[dynamics->model_q_indices[i]] = q_model[i];
        }
        const Eigen::VectorXd &gravity = pinocchio::computeGeneralizedGravity(
            dynamics->model, *dynamics->data, pin_q);
        for (size_t i = 0u; i < ARM_DYNAMICS_CONTROLLED_JOINTS; ++i) {
            tau_gravity[i] = gravity[dynamics->controlled_v_indices[i]];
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
