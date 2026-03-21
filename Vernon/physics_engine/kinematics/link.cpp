#include "link.h"
#include "physics_engine/rigid_body.h"

namespace vernon {
namespace physics {
namespace kinematics {

Link::Link(std::string name) : Object(std::move(name)) { physics_body_ = std::make_unique<RigidBody>(); }

double Link::mass() const { return dynamic_cast<RigidBody *>(physics_body_.get())->mass(); }

Eigen::Matrix3d Link::inertia() const { return dynamic_cast<RigidBody *>(physics_body_.get())->inertia(); }

void Link::setMass(double mass) { dynamic_cast<RigidBody *>(physics_body_.get())->setMass(mass); }

void Link::setInertia(Eigen::Matrix3d inertia) {
    dynamic_cast<RigidBody *>(physics_body_.get())->setInertia(std::move(inertia));
}

} // namespace kinematics
} // namespace physics
} // namespace vernon