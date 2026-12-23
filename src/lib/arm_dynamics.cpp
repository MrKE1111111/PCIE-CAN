#include "arm_dynamics.h"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>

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
    std::array<int, ARM_DYNAMICS_CONTROLLED_JOINTS> controlled_q_indices{};
    std::array<int, ARM_DYNAMICS_CONTROLLED_JOINTS> controlled_v_indices{};
    pinocchio::JointIndex tcp_joint_id = 0u;
};

static const Eigen::Vector3d kTcpOffset(0.05, 0.0, 0.0);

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
            candidate->controlled_q_indices[i] = candidate->model.idx_qs[joint];
            if (i == ARM_DYNAMICS_CONTROLLED_JOINTS - 1u) {
                candidate->tcp_joint_id = joint;
            }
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

static int make_pin_q(arm_dynamics_t *dynamics, const double *q_model,
                      size_t q_count, Eigen::VectorXd *pin_q, char *error,
                      size_t error_size)
{
    if (dynamics == nullptr || q_model == nullptr || pin_q == nullptr) {
        set_error(error, error_size, "invalid Pinocchio position argument");
        return -1;
    }
    if (q_count != dynamics->model_q_indices.size()) {
        set_error(error, error_size, "full-model position count is incorrect");
        return -1;
    }
    *pin_q = Eigen::VectorXd::Zero(dynamics->model.nq);
    for (size_t i = 0u; i < q_count; ++i) {
        if (!std::isfinite(q_model[i])) {
            set_error(error, error_size, "non-finite full-model joint position");
            return -1;
        }
        (*pin_q)[dynamics->model_q_indices[i]] = q_model[i];
    }
    return 0;
}

static Eigen::Matrix3d skew(const Eigen::Vector3d &v)
{
    Eigen::Matrix3d result;
    result << 0.0, -v.z(), v.y(),
              v.z(), 0.0, -v.x(),
              -v.y(), v.x(), 0.0;
    return result;
}

static int compute_pose_and_jacobian(arm_dynamics_t *dynamics,
                                     const Eigen::VectorXd &pin_q,
                                     Eigen::Vector3d *position,
                                     Eigen::Matrix3d *rotation,
                                     Eigen::Matrix<double, 6, ARM_DYNAMICS_CONTROLLED_JOINTS> *jacobian)
{
    if (dynamics->tcp_joint_id == 0u) return -1;
    pinocchio::forwardKinematics(dynamics->model, *dynamics->data, pin_q);
    const pinocchio::SE3 &oMw = dynamics->data->oMi[dynamics->tcp_joint_id];
    *rotation = oMw.rotation();
    *position = oMw.translation() + (*rotation) * kTcpOffset;
    if (jacobian != nullptr) {
        pinocchio::computeJointJacobians(dynamics->model, *dynamics->data, pin_q);
        Eigen::Matrix<double, 6, Eigen::Dynamic> full =
            Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, dynamics->model.nv);
        // Linear rows must refer to the wrist origin before shifting to the TCP.
        pinocchio::getJointJacobian(dynamics->model, *dynamics->data,
                                    dynamics->tcp_joint_id,
                                    pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, full);
        const Eigen::Vector3d r_world = (*rotation) * kTcpOffset;
        for (size_t i = 0u; i < ARM_DYNAMICS_CONTROLLED_JOINTS; ++i) {
            const int v = dynamics->controlled_v_indices[i];
            jacobian->template block<3, 1>(0, i) = full.block<3, 1>(0, v) -
                                                   skew(r_world) * full.block<3, 1>(3, v);
            jacobian->template block<3, 1>(3, i) = full.block<3, 1>(3, v);
        }
    }
    return 0;
}

extern "C" int arm_dynamics_compute_tcp_pose(
    arm_dynamics_t *dynamics, const double *q_model, size_t q_count,
    double position[ARM_DYNAMICS_TCP_POSITION_DIM], double rotation_row_major[9],
    char *error, size_t error_size)
{
    if (position == nullptr || rotation_row_major == nullptr) {
        set_error(error, error_size, "TCP pose output is null");
        return -1;
    }
    try {
        Eigen::VectorXd pin_q;
        if (make_pin_q(dynamics, q_model, q_count, &pin_q, error, error_size) != 0)
            return -1;
        Eigen::Vector3d p;
        Eigen::Matrix3d R;
        if (compute_pose_and_jacobian(dynamics, pin_q, &p, &R, nullptr) != 0) {
            set_error(error, error_size, "TCP wrist joint is not configured");
            return -1;
        }
        for (int i = 0; i < 3; ++i) position[i] = p[i];
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) rotation_row_major[r * 3 + c] = R(r, c);
        return 0;
    } catch (const std::exception &exception) {
        set_error(error, error_size, exception.what());
        return -1;
    } catch (...) {
        set_error(error, error_size, "unknown Pinocchio TCP pose error");
        return -1;
    }
}

extern "C" int arm_dynamics_compute_tcp_jacobian(
    arm_dynamics_t *dynamics, const double *q_model, size_t q_count,
    double jacobian[ARM_DYNAMICS_TCP_JACOBIAN_DIM], char *error, size_t error_size)
{
    if (jacobian == nullptr) {
        set_error(error, error_size, "TCP Jacobian output is null");
        return -1;
    }
    try {
        Eigen::VectorXd pin_q;
        if (make_pin_q(dynamics, q_model, q_count, &pin_q, error, error_size) != 0)
            return -1;
        Eigen::Vector3d p;
        Eigen::Matrix3d R;
        Eigen::Matrix<double, 6, ARM_DYNAMICS_CONTROLLED_JOINTS> J;
        if (compute_pose_and_jacobian(dynamics, pin_q, &p, &R, &J) != 0) {
            set_error(error, error_size, "TCP wrist joint is not configured");
            return -1;
        }
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < static_cast<int>(ARM_DYNAMICS_CONTROLLED_JOINTS); ++c)
                jacobian[r * ARM_DYNAMICS_CONTROLLED_JOINTS + c] = J(r, c);
        return 0;
    } catch (const std::exception &exception) {
        set_error(error, error_size, exception.what());
        return -1;
    } catch (...) {
        set_error(error, error_size, "unknown Pinocchio TCP Jacobian error");
        return -1;
    }
}

extern "C" int arm_dynamics_compute_tcp_force_torque(
    arm_dynamics_t *dynamics, const double *q_model, size_t q_count,
    const double force_xyz[ARM_DYNAMICS_TCP_POSITION_DIM],
    double tau_force[ARM_DYNAMICS_CONTROLLED_JOINTS], char *error, size_t error_size)
{
    if (force_xyz == nullptr || tau_force == nullptr) {
        set_error(error, error_size, "TCP force output is null");
        return -1;
    }
    for (size_t i = 0u; i < ARM_DYNAMICS_TCP_POSITION_DIM; ++i) {
        if (!std::isfinite(force_xyz[i])) {
            set_error(error, error_size, "non-finite TCP force");
            return -1;
        }
    }
    try {
        Eigen::VectorXd pin_q;
        if (make_pin_q(dynamics, q_model, q_count, &pin_q, error, error_size) != 0)
            return -1;
        Eigen::Vector3d p;
        Eigen::Matrix3d R;
        Eigen::Matrix<double, 6, ARM_DYNAMICS_CONTROLLED_JOINTS> J;
        if (compute_pose_and_jacobian(dynamics, pin_q, &p, &R, &J) != 0) {
            set_error(error, error_size, "TCP wrist joint is not configured");
            return -1;
        }
        const Eigen::Vector3d f(force_xyz[0], force_xyz[1], force_xyz[2]);
        for (size_t i = 0u; i < ARM_DYNAMICS_CONTROLLED_JOINTS; ++i)
            tau_force[i] = J.block<3, 1>(0, i).dot(f);
        return 0;
    } catch (const std::exception &exception) {
        set_error(error, error_size, exception.what());
        return -1;
    } catch (...) {
        set_error(error, error_size, "unknown Pinocchio TCP force error");
        return -1;
    }
}

extern "C" int arm_dynamics_compute_vertical_approach(
    arm_dynamics_t *dynamics, const double *q_model, size_t q_count, double lift_m,
    double q_approach[ARM_DYNAMICS_CONTROLLED_JOINTS], char *error, size_t error_size)
{
    if (q_approach == nullptr || !std::isfinite(lift_m) || lift_m <= 0.0 || lift_m > 0.25) {
        set_error(error, error_size, "lift must be finite and in (0, 0.25] m");
        return -1;
    }
    try {
        Eigen::VectorXd pin_q;
        if (make_pin_q(dynamics, q_model, q_count, &pin_q, error, error_size) != 0)
            return -1;
        Eigen::Vector3d p;
        Eigen::Matrix3d R;
        Eigen::Matrix<double, 6, ARM_DYNAMICS_CONTROLLED_JOINTS> J;
        if (compute_pose_and_jacobian(dynamics, pin_q, &p, &R, &J) != 0) {
            set_error(error, error_size, "TCP wrist joint is not configured");
            return -1;
        }
        const Eigen::Vector3d target_p = p + Eigen::Vector3d(0.0, 0.0, lift_m);
        Eigen::VectorXd q = pin_q;
        constexpr double damping = 1.0e-3;
        bool converged = false;
        for (unsigned int iteration = 0u; iteration < 160u; ++iteration) {
            Eigen::Vector3d current_p;
            Eigen::Matrix3d current_R;
            Eigen::Matrix<double, 6, ARM_DYNAMICS_CONTROLLED_JOINTS> current_J;
            compute_pose_and_jacobian(dynamics, q, &current_p, &current_R, &current_J);
            Eigen::Matrix<double, 6, 1> error6;
            error6.head<3>() = target_p - current_p;
            error6.tail<3>() = current_R * pinocchio::log3(current_R.transpose() * R);
            if (error6.head<3>().norm() < 1.0e-5 && error6.tail<3>().norm() < 1.0e-4) {
                converged = true;
                break;
            }
            Eigen::Matrix<double, 6, 6> A = current_J * current_J.transpose();
            A.diagonal().array() += damping * damping;
            Eigen::Matrix<double, 7, 1> dq = current_J.transpose() * A.ldlt().solve(error6);
            const double step_norm = dq.norm();
            if (step_norm > 0.08) dq *= 0.08 / step_norm;
            for (size_t i = 0u; i < ARM_DYNAMICS_CONTROLLED_JOINTS; ++i) {
                const int qi = dynamics->controlled_q_indices[i];
                q[qi] += dq[static_cast<int>(i)];
                q[qi] = std::max(dynamics->model.lowerPositionLimit[qi],
                                 std::min(dynamics->model.upperPositionLimit[qi], q[qi]));
            }
        }
        if (!converged) {
            set_error(error, error_size, "vertical approach IK did not converge");
            return -1;
        }
        for (size_t i = 0u; i < ARM_DYNAMICS_CONTROLLED_JOINTS; ++i)
            q_approach[i] = q[dynamics->controlled_q_indices[i]];
        return 0;
    } catch (const std::exception &exception) {
        set_error(error, error_size, exception.what());
        return -1;
    } catch (...) {
        set_error(error, error_size, "unknown Pinocchio approach IK error");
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
