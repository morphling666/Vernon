#include "link.h"
#include "geometry/common/convex_hull.h"
#include "physics_engine/rigid_body.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

Link::Link(std::string name) : Object(std::move(name)) { physics_material = std::make_unique<RigidBody>(); }

double Link::mass() const { return dynamic_cast<RigidBody *>(physics_material.get())->mass(); }

Eigen::Matrix3d Link::inertia() const { return dynamic_cast<RigidBody *>(physics_material.get())->inertia(); }

void Link::setMass(double mass) { dynamic_cast<RigidBody *>(physics_material.get())->setMass(mass); }

void Link::setInertia(Eigen::Matrix3d inertia) {
    dynamic_cast<RigidBody *>(physics_material.get())->setInertia(std::move(inertia));
}

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon