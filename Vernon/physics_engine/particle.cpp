#include "particle.h"
#include "scene/object.h"

namespace Vernon {
namespace PhysicsEngine {

// v0, a0, f0
template <typename T>
ParticleBase<T>::ParticleBase(Object *object): _object(object) {}

template <typename T> T ParticleBase<T>::mass() const { return _inertia(0, 0); }

template <typename T> void ParticleBase<T>::setMass(T mass) {
    _inertia(0, 0) = mass;
    _inertia(1, 1) = mass;
    _inertia(2, 2) = mass;
}

template <typename T> void ParticleBase<T>::updateCurrentStateImpl() {
    // inertia matrix need not to update
}

Particle::Particle(Object *object) : ParticleBase<double>(object), PhysicsMaterial(PhysicsMaterialType::Particle) {}

void Particle::updateCurrentState() { ParticleBase<double>::updateCurrentStateImpl(); }

void Particle::step(double delta_t) {
    // a = f / m;
    // v = a * t + v0; v0 = _velocity
    // x = a * t * t / 2 + v0 * t + x0; x0 = _position
    _accelerate = _force / mass();
    _velocity += _accelerate * delta_t;

    Eigen::Vector3d delta_q = _velocity * delta_t;
    _position += delta_q;

    updateConfiguration(delta_q);
}

void Particle::updateConfiguration(const Eigen::VectorXd &q) {
    // _object->translate(q.cast<float>());
    _object->geometries().visit([&](auto&& geo) {
        geo->translate(q.cast<float>());
    });
}

template class Vernon::PhysicsEngine::ParticleBase<double>;
template class Vernon::PhysicsEngine::ParticleBase<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

} // namespace PhysicsEngine
} // namespace Vernon