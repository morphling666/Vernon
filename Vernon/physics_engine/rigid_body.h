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
    const Eigen::Vector<T, 7> &configuration() const;
    const MotionVector<T> &velocity() const;
    ForceVector<T> &force();

    const SpatialMatrix<T> &inertiaTerm() const { return inertia_term; }
    const SpatialVector<T> &CTerm() const { return C_term; }

    SpatialMatrix<T> calcInertiaTerm(const Eigen::Quaternion<T> &orient) const;

    void addForce(const Eigen::Vector3<T> &f, const Eigen::Vector3<T> &position);

protected:
    void updateCurrentStateImpl();

    SpatialMatrix<T> inverseInertia() const;
    // rest frame inertia matrix
    SpatialMatrix<T> _inertia{SpatialMatrix<T>::Zero()};

    Eigen::Vector3<T> gravity{0, 0, -gravity_acc};
    // I, block(0, 0, 3, 3) is inertia matrix, block(3, 3, 3, 3) is mass matrix
    SpatialMatrix<T> inertia_term{SpatialMatrix<T>::Zero()};
    // Coriolis and centrifugal forces and gravity term
    SpatialVector<T> C_term{SpatialVector<T>::Zero()};

    // q, 7 configuration state, 4 orient and 3 translate
    Eigen::Vector<T, 7> _configuration{Eigen::Vector<T, 7>::Zero()};
    // v, represents [w, v]
    MotionVector<T> generalized_velocity{MotionVector<T>::Zero()};
    // a / v_dot represents [w_dot, v_dot]
    MotionVector<T> generalized_accelerate{MotionVector<T>::Zero()};
    // tau, a.k.a [torque, force]
    ForceVector<T> generalized_force{ForceVector<T>::Zero()};

    Object *_object{nullptr};
};

class RigidBody : public RigidBodyBase<double>, public PhysicsMaterial {
public:
    RigidBody(Object *object = nullptr);
    void initializeState();
    void updateCurrentState() override;
    void step(double delta_t) override;
    void reset() override;
    void updateConfiguration(const MotionVectord &v, const Eigen::Vector<double, 7> &q);
    /// \brief get next configuration and generalized velocity
    std::pair<MotionVectord, Eigen::Vector<double, 7>> integration(const MotionVectord &delta_v, double delta_t);
    std::pair<MotionVectord, Eigen::Vector<double, 7>> integration(const Eigen::Vector<double, 7> &q,
                                                                   const MotionVectord &v, const MotionVectord &delta_v,
                                                                   double delta_t) const;

    void inferInertiaFromGeometry();
};

} // namespace PhysicsEngine
} // namespace Vernon

extern template class Vernon::PhysicsEngine::RigidBodyBase<double>;
extern template class Vernon::PhysicsEngine::RigidBodyBase<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

#endif
