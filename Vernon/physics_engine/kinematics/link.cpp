#include "link.h"
#include "geometry/common/convex_hull.h"
#include "physics_engine/rigid_body.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

Link::Link(std::string name) : Object(std::move(name)) { physics_material = std::make_unique<RigidBody>(); }

float &Link::mass() { return dynamic_cast<RigidBody *>(physics_material.get())->mass(); }

const float &Link::mass() const { return dynamic_cast<RigidBody *>(physics_material.get())->mass(); }

Eigen::Matrix3f &Link::inertia() { return dynamic_cast<RigidBody *>(physics_material.get())->inertia(); }

const Eigen::Matrix3f &Link::inertia() const { return dynamic_cast<RigidBody *>(physics_material.get())->inertia(); }

RigidBody &Link::rigidBody() { return *dynamic_cast<RigidBody *>(physics_material.get()); }

const RigidBody &Link::rigidBody() const { return *dynamic_cast<RigidBody *>(physics_material.get()); }

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon