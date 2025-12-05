#pragma once
#ifndef VERNON_ROBOT_H
#define VERNON_ROBOT_H

#include "physics_engine/multibody.h"
#include "scene/collision_system.h"

namespace vernon {
namespace robotics {

struct ReferenceFrame {
    std::string name;
    std::string link;
    Eigen::Vector3d xyz;
};

/// \brief robot
class Robot : public Object {
public:
    Robot(std::string name = "");

    int degreeOfFreedom() const { return skeleton_.degreeOfFreedom(); }
    int configLength() const;

    void addLink(const std::shared_ptr<physics::kinematics::Link> &link);
    void addJoint(const std::shared_ptr<physics::kinematics::Joint> &joint);
    void addActuator(const std::shared_ptr<physics::kinematics::Actuator> &actuator);
    void addReferenceFrame(const ReferenceFrame &ref_frame);
    void build();

    /// \brief state vector x which composed with q(configuration) and v(generalized velocity)
    void setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv);

    /// \brief joint space force u
    void setInputForce(const Eigen::VectorXd &input);
    [[nodiscard]] Eigen::VectorXd getStateVector() const;
    /// \brief get reference frame
    [[nodiscard]] const ReferenceFrame &getReferenceFrame(const std::string &name) const;
    /// \brief linearize on given state and input
    /// \return A matrix (\partial{f}/\partial{X}) and B matrix(\partial{f}/\partial{u})
    [[nodiscard]] std::array<Eigen::MatrixXd, 2> linearize(const Eigen::VectorXd &state,
                                                           const Eigen::VectorXd &input) const;

    [[nodiscard]] physics::MultiBodyAutoDiff *getModel() const;

    [[nodiscard]] const physics::kinematics::Joint *getJoint(const std::string &name) const;
    [[nodiscard]] const physics::kinematics::Link *getLink(const std::string &name) const;
    /// \brief compute joint torque regressor (Y regressor)
    /// \param q: configuration
    /// \param v: velocity
    /// \param v_dot: acceleration
    /// \return joint torque regressor
    Eigen::MatrixXd computeJointTorqueRegressor(const Eigen::VectorXd &q, const Eigen::VectorXd &v,
                                                const Eigen::VectorXd &v_dot);

    virtual void update(const std::vector<ObjectCollision> &collisions) {}

    double mass() const;
    Eigen::Matrix3d inertia() const;
    Eigen::Vector3d centerOfMass() const;

private:
    physics::kinematics::Skeleton skeleton_;
    std::unique_ptr<physics::MultiBodyAutoDiff> model_;
    Eigen::MatrixXd input_matrix_;
    std::unordered_map<std::string, ReferenceFrame> ref_frames_;
};

} // namespace robotics
} // namespace vernon
#endif
