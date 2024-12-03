#ifndef PARTICLE_H
#define PARTICLE_H

#include <eigen3/Eigen/Eigen>

#include "physics_material.h"
#include <unsupported/Eigen/AutoDiff>

namespace Vernon {

class Object;
namespace PhysicsEngine {

template <typename T> class ParticleBase {
public:
    ParticleBase(Object *object = nullptr);

    T mass() const;
    void setMass(T mass);

    void addForce(const Eigen::Vector3<T> &force) { _force += force; }
    void setForce(const Eigen::Vector3<T> &force) { _force = force; }

protected:
    void updateCurrentStateImpl();
    Eigen::Matrix3<T> _inertia{Eigen::Matrix3<T>::Zero()};

    Eigen::Vector3<T> _position;
    Eigen::Vector3<T> _velocity;
    Eigen::Vector3<T> _accelerate;
    Eigen::Vector3<T> _force;
    Object *_object;
};

class Particle : public ParticleBase<double>, public PhysicsMaterial {
public:
    Particle(Object *object = nullptr);
    void step(double delta_t) override;
    void updateCurrentState() override;
    void updateConfiguration(const Eigen::VectorXd &q);
};

} // namespace PhysicsEngine
} // namespace Vernon

extern template class Vernon::PhysicsEngine::ParticleBase<double>;
extern template class Vernon::PhysicsEngine::ParticleBase<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

#endif