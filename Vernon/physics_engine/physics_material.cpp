#include "physics_material.h"
#include "logger/logger.h"
#include "scene/object.h"

namespace vernon {
namespace physics {

PhysicsMaterial::PhysicsMaterial(PhysicsMaterialType type) : _type(type) {}
PhysicsMaterialType PhysicsMaterial::type() const { return _type; }

} // namespace physics
} // namespace vernon
