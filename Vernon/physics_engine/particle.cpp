#include "particle.h"
#include "scene/object.h"

namespace Vernon {
namespace PhysicsEngine {

// v0, a0, f0
template <typename T> ParticleBase<T>::ParticleBase(Object *object) : _object(object) {}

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
    Eigen::Vector3d next_q_dot = _velocity + _accelerate * delta_t;

    Eigen::Vector3d next_q = _position + next_q_dot * delta_t;

    updateConfiguration(next_q_dot, next_q);
}

void Particle::reset() {
    // rest frame to rest frame
    _object->frame() = _object->restFrame();
    _object->geometries().visit([](auto &&geo) { geo->frame() = geo->restFrame(); });
    _object->colliders().visit([](auto &&cld) { cld->frame() = cld->restFrame(); });
    // recompute relative frame
    _object->updateSelfAndSubTreeFrame(Utils::FrameUpdateRule::KeepWorldFrame);
}

void Particle::updateConfiguration(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q) {
    _velocity = q_dot;
    _position = q;
    reset();
    // only transform frame and subtree
    _object->translate(q.cast<float>(), Utils::Transform3f::FrameUpdate | Utils::Transform3f::SubTreeUpdate);
}

template class Vernon::PhysicsEngine::ParticleBase<double>;
template class Vernon::PhysicsEngine::ParticleBase<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

} // namespace PhysicsEngine
} // namespace Vernon