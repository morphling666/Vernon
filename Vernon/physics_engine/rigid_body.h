#ifndef RIGID_BODY_H
#define RIGID_BODY_H

#include "physics_material.h"
#include "spatial_algebra.hpp"

#include <unsupported/Eigen/AutoDiff>

namespace Vernon {

class Object;

namespace PhysicsEngine {

template <typename T> class RigidBodyBase {
public:
    RigidBodyBase(Object *object = nullptr);

    void setMass(T mass);
    void setInertia(Eigen::Matrix3<T> inertia);
    T mass() const;
    Eigen::Matrix3<T> inertia() const;
    Eigen::Vector3<T> angularVelocity() const;
    Eigen::Vector3<T> linearVelocity() const;
    const MotionVector<T> &position() const;
    const MotionVector<T> &velocity() const;
    ForceVector<T> &force();

    const SpatialMatrix<T> &inertiaTerm() const { return inertia_term; }
    const SpatialVector<T> &CTerm() const { return C_term; }

    SpatialMatrix<T> calcInertiaTerm(const MotionVector<T> &q) const;

    void setForce(Eigen::Vector3<T> f, const Eigen::Vector3<T> &position);

protected:
    void updateCurrentStateImpl();

    SpatialMatrix<T> inverseInertia() const;
    // static state inertia matrix
    SpatialMatrix<T> _inertia{SpatialMatrix<T>::Zero()};
    // default 6 dof, 3 translate and 3 rotate
    Eigen::Quaternion<T> orient{Eigen::Quaternion<T>::Identity()};
    Eigen::Vector3<T> displacement{Eigen::Vector3<T>::Zero()};

    Eigen::Vector3<T> gravity{0, 0, -gravity_acc};
    // external force
    // I, block(0, 0, 3, 3) is inertia matrix, block(3, 3, 3, 3) is mass matrix
    SpatialMatrix<T> inertia_term{SpatialMatrix<T>::Zero()};
    // Coriolis and centrifugal forces and gravity term
    SpatialVector<T> C_term{SpatialVector<T>::Zero()};
    // fx[i]
    // std::vector<ForceVectord> external_force;

    // p / q, in 6 dof rigid body spatial vector is equvalent to generalized vector
    MotionVector<T> generalized_position{MotionVector<T>::Zero()};
    // v / q_dot, a.k.a. [w, v]
    MotionVector<T> generalized_velocity{MotionVector<T>::Zero()};
    // a / q_dot_dot
    MotionVector<T> generalized_accelerate{MotionVector<T>::Zero()};
    // f / tau
    ForceVector<T> generalized_force{ForceVector<T>::Zero()};

    Object *_object;
};

class RigidBody : public RigidBodyBase<double>, public PhysicsMaterial {
public:
    RigidBody(Object *object = nullptr);
    void initializeState();
    void updateCurrentState() override;
    void step(double delta_t) override;
    void reset() override;
    void updateConfiguration(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q);
};

} // namespace PhysicsEngine
} // namespace Vernon

extern template class Vernon::PhysicsEngine::RigidBodyBase<double>;
extern template class Vernon::PhysicsEngine::RigidBodyBase<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

#endif
