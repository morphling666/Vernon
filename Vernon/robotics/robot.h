#pragma once
#ifndef VERNON_ROBOT_H
#define VERNON_ROBOT_H

#include "physics/articulation.h"
#include "physics/multibody.h"
#include "physics/physics_components.h"

#include <memory>
#include <string>
#include <vector>

namespace vernon {
namespace robotics {

using LinkPose = utils::RigidTransform<f64, 3>;

/// The articulation's equations of motion at a state: the kinematics, whose `tau` is the bias force of gravity and
/// Coriolis terms, and the mass matrix.
struct RobotDynamics {
    physics::IKResult<f64> kinematics;
    Eigen::MatrixXd mass;
};

/// The controller's view of the articulation at `root` in a world, which must outlive it. The robot's parts are the
/// entities `root` owns (`world::OwnedBy`): its links and what they carry, such as colliders and named reference
/// frames.
class Robot {
public:
    /// `root` must be the root of an articulation.
    Robot(world::World &world, world::Entity root);
    virtual ~Robot() = default;

    world::World &world() const { return *world_; }
    world::Entity root() const { return root_; }
    const physics::Articulation &articulation() const;
    const physics::kinematics::LinkTree &skeleton() const { return *skeleton_; }

    int degreeOfFreedom() const { return skeleton().degreeOfFreedom(); }
    int configLength() const { return skeleton().configLength(); }

    /// \brief state vector x which composed with q(configuration) and v(generalized velocity); places the links.
    void setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv);
    /// \brief joint space force u for the next step
    void setInputForce(const Eigen::VectorXd &input);
    [[nodiscard]] Eigen::VectorXd getStateVector() const;
    /// \brief linearize on given state and input
    /// \return A matrix (\partial{f}/\partial{X}) and B matrix(\partial{f}/\partial{u})
    [[nodiscard]] std::array<Eigen::MatrixXd, 2> linearize(const Eigen::VectorXd &state,
                                                           const Eigen::VectorXd &input) const;
    [[nodiscard]] physics::MultiBodyAutoDiff *getModel() const { return autodiff_model_.get(); }
    [[nodiscard]] RobotDynamics dynamics() const;

    /// The first configuration and velocity entries of joint `joint_name`.
    [[nodiscard]] std::pair<int, int> stateOffset(const std::string &joint_name) const;
    /// The bone of the link joint `joint_name` moves.
    [[nodiscard]] int jointBone(const std::string &joint_name) const;
    /// Every part, nearer owners first: a link's colliders are owned by the link, not by the root.
    [[nodiscard]] std::vector<world::Entity> parts() const;
    /// The part named `name`; none when no part has the name.
    [[nodiscard]] Option<world::Entity> part(const std::string &name) const;
    /// The bone of the link that `part` moves with: its nearest spatial ancestor, itself included, among the links.
    [[nodiscard]] Option<int> boneOf(world::Entity part) const;
    /// Where `entity` is in world space; none unless it is placed by a rigid transform.
    [[nodiscard]] Option<LinkPose> worldPose(world::Entity entity) const;
    /// The world pose of bone `bone`'s link.
    [[nodiscard]] LinkPose linkPose(int bone) const;

    /// \brief compute joint torque regressor (Y regressor)
    /// \param q: configuration
    /// \param v: velocity
    /// \param v_dot: acceleration
    /// \return joint torque regressor
    Eigen::MatrixXd computeJointTorqueRegressor(const Eigen::VectorXd &q, const Eigen::VectorXd &v,
                                                const Eigen::VectorXd &v_dot);

    /// Runs the robot's controller before the next physics step, `time_step` seconds long.
    virtual void update(f64) {}

    double mass() const;
    /// About the center of mass, along world axes.
    Eigen::Matrix3d inertia() const;
    Eigen::Vector3d centerOfMass() const;

private:
    world::World *world_;
    world::Entity root_;
    /// The articulation's model when the robot was made, which the dynamics models point into.
    std::shared_ptr<const physics::kinematics::LinkTree> skeleton_;
    physics::MultibodyMinimalCoordinates<f64> model_;
    std::unique_ptr<physics::MultiBodyAutoDiff> autodiff_model_;
};

} // namespace robotics
} // namespace vernon
#endif
