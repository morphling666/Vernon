#include "robot.h"
#include "logger/logger.h"
#include "math/autodiff.h"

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
