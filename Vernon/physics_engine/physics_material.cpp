#include "physics_material.h"

namespace vernon::physics {

PhysicsBody::PhysicsBody(PhysicsBodyType type) : type_(type) {}

PhysicsBodyType PhysicsBody::type() const { return type_; }

void PhysicsBody::prepare() {}

void PhysicsBody::reset() {}

void PhysicsBody::updateCurrentState() {}

void PhysicsBody::step(double delta_t) {}

} // namespace vernon::physics
