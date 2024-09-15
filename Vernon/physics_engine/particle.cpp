#include "particle.h"

namespace Vernon {
namespace PhysicsEngine {

// v0, a0, f0
Particle::Particle()
    : PhysicsMaterial(PhysicsMaterialType::Particle), _velocity(0, 0, 0), _accelerate(0, 0, 0), _force(0, 0, 0) {}

void Particle::update(float delta_t) {
    // a = f / m;
    // v = a * t + v0; v0 = _velocity
    // x = a * t * t / 2 + v0 * t + x0; x0 = _position
    _accelerate = _force / _mass;
    _position += _accelerate * (delta_t * delta_t / 2) + _velocity * delta_t;
    _velocity += _accelerate * delta_t;
}

} // namespace PhysicsEngine
} // namespace Vernon