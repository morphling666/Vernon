#include "robot.h"
#include "Eigen/src/Core/Matrix.h"
#include "logger/logger.h"
#include "math/autodiff.h"
#include "utils/format.hpp"

using namespace vernon::physics;

namespace vernon {
namespace robotics {

Robot::Robot(std::string name) : Object(std::move(name)) {}

void Robot::addLink(const std::shared_ptr<physics::kinematics::Link> &link) { skeleton_.addLink(link); }

void Robot::addJoint(const std::shared_ptr<physics::kinematics::Joint> &joint) { skeleton_.addJoint(joint); }

void Robot::addActuator(const std::shared_ptr<physics::kinematics::Actuator> &actuator) {
    skeleton_.addActuator(actuator);
}

void Robot::addReferenceFrame(const ReferenceFrame &ref_frame) { ref_frames_[ref_frame.name] = ref_frame; }

const ReferenceFrame &Robot::getReferenceFrame(const std::string &name) const { return ref_frames_.at(name); }

void Robot::build() {
    skeleton_.finalize();
    // after finalize, maybe some extra links (world link)/joints (floating-base joint) will be added
    for (auto &link : skeleton_.links()) {
        packIntoGroup(link.second.get(), false);
    }

    for (auto &joint : skeleton_.joints()) {
        packIntoGroup(joint.second.get(), false);
    }
    // set robot as world link's parent
    skeleton_.getLinkById(0)->setTransformParent(this);
    // set robot as base joint's(fixed/floating joint) parent
    kinematics::Joint *base_joint = skeleton_.getJointById(1);
    base_joint->setTransformParent(this);

    utils::println("robot={}, DoF={}", name(), degreeOfFreedom());
    physics_material_ = std::make_unique<physics::MultiBody>(&skeleton_);
    model_ = std::make_unique<physics::MultiBodyAutoDiff>(&skeleton_);

    int dof = skeleton_.degreeOfFreedom();
    int config_len = skeleton_.configLength();
    Eigen::VectorXd configuration = Eigen::VectorXd::Zero(config_len);
    if (auto *floating_base = dynamic_cast<kinematics::FloatingJoint *>(base_joint)) {
        // make the orientation of floating base joint is identity
        configuration(0) = 1;
    }
    setStateVector(configuration, Eigen::VectorXd::Zero(dof));
    /// TODO: consider the actuator number
    input_matrix_ = Eigen::MatrixXd::Identity(dof, dof);
}

int Robot::configLength() const { return skeleton_.configLength(); }

void Robot::setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv) {
    int dof = skeleton_.degreeOfFreedom();
    if (auto *multibody = dynamic_cast<physics::MultiBody *>(physicsMaterial())) {
        multibody->updateConfiguration(gv, configuration);
        multibody->updateCurrentState();
    }
}

void Robot::setInputForce(const Eigen::VectorXd &input) {
    if (auto *multibody = dynamic_cast<physics::MultiBody *>(physicsMaterial())) {
        multibody->generalizedForce() = input_matrix_ * input;
    }
}

Eigen::VectorXd Robot::getStateVector() const {
    int config_len = skeleton_.configLength();
    int dof = skeleton_.degreeOfFreedom();
    Eigen::VectorXd state_vector(config_len + dof);
    const auto *multibody = dynamic_cast<const physics::MultiBody *>(physics_material_.get());
    state_vector.segment(0, config_len) = multibody->configurationState();
    state_vector.segment(config_len, dof) = multibody->generalizedVelocity();
    return state_vector;
}

/// \brief linearize on given state and input
/// \return A matrix (\partial{f}/\partial{X}) and B matrix(\partial{f}/\partial{u})
std::array<Eigen::MatrixXd, 2> Robot::linearize(const Eigen::VectorXd &state, const Eigen::VectorXd &input) const {
    return ForwardDiff::jacobian(
        [this](const AutoDiffVectord &state, const AutoDiffVectord &u) {
            int dof = skeleton_.degreeOfFreedom();
            int config_len = skeleton_.configLength();
            // note: composed with [gv, gv_dot] instead of [q_dot, gv_dot]
            AutoDiffVectord result(dof + dof);
            result.segment(0, dof) = state.segment(config_len, dof);
            /// TODO: consider the actuator number
            result.segment(dof, dof) =
                model_
                    ->forwardKinematics(input_matrix_ * u, state.segment(config_len, dof), state.segment(0, config_len))
                    .gv_dot;
            return result;
        },
        state, input);
}

physics::MultiBodyAutoDiff *Robot::getModel() const { return model_.get(); }

const physics::kinematics::Joint *Robot::getJoint(const std::string &name) const {
    return skeleton_.getJointByName(name);
}

const physics::kinematics::Link *Robot::getLink(const std::string &name) const { return skeleton_.getLinkByName(name); }

Eigen::MatrixXd Robot::computeJointTorqueRegressor(const Eigen::VectorXd &q, const Eigen::VectorXd &v,
                                                   const Eigen::VectorXd &v_dot) {
    int link_num = skeleton_.links().size();
    int dof = degreeOfFreedom();
    constexpr int param_num = 10;
    // [m, m*c_x, m*c_y, m*c_z, I_xx, I_yy, I_zz, I_xy, I_xz, I_yz]
    int total_param_num = (link_num - 1) * param_num;
    Eigen::VectorXd theta = Eigen::VectorXd::Ones(total_param_num);
    for (int i = 1; i < link_num; ++i) {
        int base_idx = (i - 1) * param_num;
        theta.segment<3>(base_idx + 7) = Eigen::Vector3d::Zero();
    }
    // M(q) + C(q, v) = tau = Y(q, v, v_dot) * theta
    auto result = ForwardDiff::jacobian(
        [this, param_num, link_num, &q, &v, &v_dot](const AutoDiffVectord &param) {
            std::vector<SpatialMatrix<AutoDiffXd>> sp_inertia(link_num);
            for (int i = 1; i < link_num; ++i) {
                Eigen::Matrix3<AutoDiffXd> inertia;
                int base_idx = (i - 1) * param_num;
                inertia(0, 0) = param(base_idx + 4);
                inertia(0, 1) = param(base_idx + 7);
                inertia(0, 2) = param(base_idx + 8);
                inertia(1, 0) = inertia(0, 1);
                inertia(1, 1) = param(base_idx + 5);
                inertia(1, 2) = param(base_idx + 9);
                inertia(2, 0) = inertia(0, 2);
                inertia(2, 1) = inertia(1, 2);
                inertia(2, 2) = param(base_idx + 6);
                // I - m*[c]*[c] = param[4: 10]
                Eigen::Matrix3<AutoDiffXd> hx = utils::euclideanCross<AutoDiffXd>(param.segment<3>(base_idx + 1));
                sp_inertia[i].block(0, 0, 3, 3) = inertia;
                sp_inertia[i].block(0, 3, 3, 3) = hx;
                sp_inertia[i].block(3, 0, 3, 3) = -hx;
                sp_inertia[i].block(3, 3, 3, 3) = param(base_idx) * Eigen::Matrix3<AutoDiffXd>::Identity();
            }
            auto ik_result = model_->inverseKinematics(sp_inertia, v_dot, v, q);
            return ik_result.tau;
        },
        theta);
    // utils::println("link num={}", link_num);
    // utils::println("q={}", q);
    // utils::println("v={}", v);
    // utils::println("vdot={}", v_dot);
    // utils::println("Y={}", result[0]);
    return result[0];
}

double Robot::mass() const {
    const auto *multibody = dynamic_cast<const physics::MultiBody *>(physics_material_.get());
    return multibody->mass();
}

Eigen::Matrix3d Robot::inertia() const {
    const auto *multibody = dynamic_cast<const physics::MultiBody *>(physics_material_.get());
    return multibody->inertia();
}

Eigen::Vector3d Robot::centerOfMass() const {
    const auto *multibody = dynamic_cast<const physics::MultiBody *>(physics_material_.get());
    return multibody->centerOfMass();
}

} // namespace robotics
} // namespace vernon
