#include "logger/logger.h"
// #include "physics_engine/kinematics/joint.h"
#include "robot.h"

using namespace vernon::physics;

namespace vernon {
namespace robotics {

Robot::Robot(std::string name) : ObjectGroup(std::move(name)) {}

void Robot::addLink(const std::shared_ptr<physics::kinematics::Link> &link) { skeleton_.addLink(link); }

void Robot::addJoint(const std::shared_ptr<physics::kinematics::Joint> &joint) { skeleton_.addJoint(joint); }

void Robot::addActuator(const std::shared_ptr<physics::kinematics::Actuator> &actuator) {
    skeleton_.addActuator(actuator);
}

void Robot::build() {
    skeleton_.finalize();
    // after finalize, maybe some extra links (world link)/joints (floating-base joint) will be added
    for (auto &link : skeleton_.links()) {
        packIntoGroup(link.second, false);
    }

    for (auto &joint : skeleton_.joints()) {
        packIntoGroup(joint.second, false);
    }
    // set robot as world link's parent
    skeleton_.getLinkById(0)->setTransformParent(this);
    // set robot as base joint's(fixed/floating joint) parent
    kinematics::Joint *base_joint = skeleton_.getJointById(1);
    base_joint->setTransformParent(this);

    utils::println("robot={}, DoF={}", name(), degreeOfFreedom());
    physics_material = std::make_unique<physics::MultiBody>(&skeleton_);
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
    const auto *multibody = dynamic_cast<const physics::MultiBody *>(physics_material.get());
    state_vector.segment(0, config_len) = multibody->configurationState();
    state_vector.segment(config_len, dof) = multibody->generalizedVelocity();
    return state_vector;
}

/// \brief linearize on given state and input
/// \return A matrix (\partial{f}/\partial{X}) and B matrix(\partial{f}/\partial{u})
std::pair<Eigen::MatrixXd, Eigen::MatrixXd> Robot::linearize(const Eigen::VectorXd &state,
                                                             const Eigen::VectorXd &input) const {
    int dof = skeleton_.degreeOfFreedom();
    int config_len = skeleton_.configLength();
    AutoDiffVectord q(config_len);
    AutoDiffVectord gv(dof);
    /// TODO: consider the actuator number
    AutoDiffVectord u(dof);
    for (int i = 0; i < config_len; ++i) {
        q(i).value() = state(i);
        q(i).derivatives().resize(config_len + 2 * dof);
        q(i).derivatives().setZero();
        q(i).derivatives()(i) = 1;
    }
    for (int i = 0; i < dof; ++i) {
        gv(i).value() = state(i + config_len);
        gv(i).derivatives().resize(config_len + 2 * dof);
        gv(i).derivatives().setZero();
        gv(i).derivatives()(i + config_len) = 1;

        u(i).value() = input(i);
        u(i).derivatives().resize(config_len + 2 * dof);
        u(i).derivatives().setZero();
        u(i).derivatives()(i + config_len + dof) = 1;
    }
    auto fk_result = model_->forwardKinematics(input_matrix_ * u, gv, q);
    AutoDiffVectord gv_dot = std::move(fk_result.gv_dot);

    // A for linearize, x_dot = Ax + Bu
    Eigen::MatrixXd A;
    // B for linearize
    Eigen::MatrixXd B;
    // x = [q, gv]
    // x_dot = f(x, u) = [q_dot = G*gv, gv_dot]
    // df / dx
    // Eigen::MatrixXd A(config_len + dof, config_len + dof);
    // df / du
    // Eigen::MatrixXd B(config_len + dof, dof);
    A.resize(config_len + dof, config_len + dof);
    // df / du
    B.resize(config_len + dof, dof);
    // d{q_dot} / dq = 0
    A.block(0, 0, config_len, config_len).setZero();
    // d{q_dot} / d{gv} = G
    /// TODO: support floating base
    A.block(0, config_len, config_len, dof).setIdentity();
    // d{q_dot} / du = 0
    B.block(0, 0, config_len, dof).setZero();
    for (int i = 0; i < dof; ++i) {
        // utils::println("autodiff q_dot_dot {}, {}", i, q_dot_dot(i).value());
        A.block(i + config_len, 0, 1, config_len + dof) =
            gv_dot(i).derivatives().segment(0, config_len + dof).transpose();
        B.block(i + config_len, 0, 1, dof) = gv_dot(i).derivatives().segment(config_len + dof, dof).transpose();
        // q_dot_dot(i).derivatives();
    }
    // utils::println("A = {}", A);
    // utils::println("B = {}", B);
    return std::make_tuple(A, B);
}

physics::MultiBodyAutoDiff *Robot::getModel() const { return model_.get(); }

} // namespace robotics
} // namespace vernon
