#include "rigid_body.h"
#include "logger/logger.h"
#include "scene/object.h"
#include "utils/utils.h"

namespace Vernon {
namespace PhysicsEngine {

template <typename T> RigidBodyBase<T>::RigidBodyBase(Object *object) : _object(object) {
    // _inertia.block(3, 3, 3, 3).setIdentity();
    // inertia_term.block(3, 3, 3, 3).setIdentity();
    _inertia.setIdentity();
    inertia_term.setIdentity();
    gravity = Eigen::Vector3<T>(0, 0, -9.8);
    // generalized_velocity(5) = 1;
}

template <typename T> void RigidBodyBase<T>::setMass(T mass) {
    _inertia.block(3, 3, 3, 3) = Eigen::Matrix3<T>::Identity() * mass;
}

template <typename T> void RigidBodyBase<T>::setInertia(Eigen::Matrix3<T> inertia) {
    _inertia.block(0, 0, 3, 3) = std::move(inertia);
}

template <typename T> T RigidBodyBase<T>::mass() const { return _inertia(3, 3); }

template <typename T> Eigen::Matrix3<T> RigidBodyBase<T>::inertia() const { return _inertia.block(0, 0, 3, 3); }

template <typename T> Eigen::Vector3<T> RigidBodyBase<T>::angularVelocity() const {
    return generalized_velocity.segment(0, 3);
}

template <typename T> Eigen::Vector3<T> RigidBodyBase<T>::linearVelocity() const {
    return generalized_velocity.segment(3, 3);
}

template <typename T> MotionVector<T> &RigidBodyBase<T>::position() { return generalized_position; }

template <typename T> MotionVector<T> &RigidBodyBase<T>::velocity() { return generalized_velocity; }

template <typename T> ForceVector<T> &RigidBodyBase<T>::force() { return generalized_force; }

template <typename T> SpatialMatrix<T> RigidBodyBase<T>::calcInertiaTerm(const MotionVector<T> &q) const {
    SpatialMatrix<T> M{SpatialMatrix<T>::Zero()};
    Eigen::Matrix3<T> R = Utils::getRotation<T>(q(0), q(1), q(2));
    M.block(0, 0, 3, 3) = R * _inertia.block(0, 0, 3, 3) * R.transpose();
    M.block(3, 3, 3, 3) = _inertia.block(3, 3, 3, 3);
    return M;
}

template <typename T> void RigidBodyBase<T>::setForce(Eigen::Vector3<T> f, const Eigen::Vector3<T> &position) {
    Eigen::Vector3<T> r = position - _object->center().cast<T>();
    // toque = r x f
    Eigen::Vector3<T> torque = Utils::euclideanCross<T>(r) * f;
    generalized_force.segment(0, 3) = std::move(torque);
    generalized_force.segment(3, 3) = std::move(f);
}

template <typename T> void RigidBodyBase<T>::updateCurrentStateImpl() {
    const MotionVector<T> &q = generalized_position;
    const MotionVector<T> &q_dot = generalized_velocity;

    // P = m * v
    // dP/dt = F = m * a
    // a = F / m
    // v = a * t + v0
    // v += a * delta_t
    // x += v * delta_t

    // L = I * w, I = R * Ibody * R.T
    // dR/dt = w x R, w x = dR/dt * R.T, (w x).T = R * d(R.T)/dt
    // dI/dt = w x R * Ibody * R.T + R * Ibody * R.T * (w x).T
    //       = w x R * Ibody * R.T - R * Ibody * R.T * (w x)
    //       = (w x) * I - I * (w x)
    // dL/dt = toruqe = I * w_dot + dI/dt * w
    //       = I * w_dot + (w x) * I * w - I * (w x) * w
    //       = I * w_dot + (w x) * I * w - 0 = I * w_dot + (w x) * I * w
    // w_dot = I.inverse() * (torque - (w x) * I * w), I.inverse() = R * Ibody.inverse() * R.T;
    Eigen::Matrix3<T> R = orient.toRotationMatrix();
    inertia_term.block(0, 0, 3, 3) = R * _inertia.block(0, 0, 3, 3) * R.transpose();
    // C = [w x I w, 0] - [0, gravity]
    // C = [w x I w, -gravity]
    C_term.segment(0, 3) =
        Utils::euclideanCross<T>(q_dot.segment(0, 3)) * inertia_term.block(0, 0, 3, 3) * q_dot.segment(0, 3);
    C_term.segment(3, 3) = -gravity;
}

template <typename T> SpatialMatrix<T> RigidBodyBase<T>::inverseInertia() const {
    SpatialMatrix<T> inv_inertia = inertia_term;
    // 1/mass
    T inv_mass = 1.0 / mass();
    inv_inertia(3, 3) = inv_mass;
    inv_inertia(4, 4) = inv_mass;
    inv_inertia(5, 5) = inv_mass;
    // R * Ibody.inverse() * R.T;
    Eigen::Matrix3<T> R = orient.toRotationMatrix();
    inv_inertia.block(0, 0, 3, 3) = R * inv_inertia.block(0, 0, 3, 3).inverse() * R.transpose();

    return inv_inertia;
}

RigidBody::RigidBody(Object *object) : RigidBodyBase<double>(object), PhysicsMaterial(PhysicsMaterialType::RigidBody) {}

void RigidBody::initializeState() { updateConfiguration(generalized_position); }

void RigidBody::updateCurrentState() { RigidBodyBase<double>::updateCurrentStateImpl(); }

void RigidBody::step(double delta_t) {
    generalized_accelerate = inverseInertia() * (generalized_force - C_term);

    // update w and v
    generalized_velocity += generalized_accelerate * delta_t;
    MotionVectord delta_q = generalized_velocity * delta_t;
    generalized_position += delta_q;
    // quaternion update
    // orient_dot = (1 / 2) * w * orient;
    Eigen::Vector3d tmp_omega = delta_t * angularVelocity() / 2.0;
    Eigen::Quaterniond tmp_q(0.0, tmp_omega.x(), tmp_omega.y(), tmp_omega.z());
    Eigen::Quaterniond delta_orient = tmp_q * orient;
    orient = Eigen::Quaternion(orient.w() + delta_orient.w(), orient.x() + delta_orient.x(),
                               orient.y() + delta_orient.y(), orient.z() + delta_orient.z());
    orient.normalize();
    // [orient, delta_x]
    Eigen::Vector<double, 7> status_delta;
    status_delta.segment(0, 4) = delta_orient.coeffs();
    status_delta.segment(4, 3) = delta_q.segment(3, 3);

    updateConfiguration(status_delta);
}

void RigidBody::reset() {
    // rest frame to rest frame
    _object->frame() = _object->restFrame();
    _object->geometries().visit([](auto &&geo) { geo->frame() = geo->restFrame(); });
    _object->colliders().visit([](auto &&cld) { cld->frame() = cld->restFrame(); });
    // recompute relative frame
    _object->updateSelfAndSubTreeFrame(Utils::FrameUpdateRule::KeepWorldFrame);
}

void RigidBody::updateConfiguration(const Eigen::VectorXd &q) {
    reset();
    // calculate transform matrix
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    Eigen::Quaternionf tmp_orient(q(3), q(0), q(1), q(2));

    transform.block(0, 0, 3, 3) = tmp_orient.toRotationMatrix();
    transform.block(0, 3, 3, 1) = q.segment<3>(4).cast<float>();
    // only transform frame and subtree
    _object->homogeneousTransform(transform, Utils::Transform3f::FrameUpdate | Utils::Transform3f::SubTreeUpdate);
}
// void RigidBody::prepare() {
//     _inertia.setZero();
//     float mass_per_point = _mass / init_status.points.size();
//     for (auto it = init_status.points.begin(); it != init_status.points.end(); ++it) {
//         Eigen::Vector3f ri = it->second - init_status.centroid;
//         _inertia += mass_per_point * (ri.transpose() * ri * Eigen::Matrix3f::Identity() - ri * ri.transpose());
//     }
// }

// void RigidBody::addForce(const Eigen::Vector3f &f, const Eigen::Vector3f &position) {
//     externel_force += f;
//     externel_torque += (position - runtime_status.centroid).cross(f);
// }

// void RigidBody::addGraviton(const Eigen::Vector3f &dir, float g) {
//     // force += _mass * g * dir;
//     gravity = _mass * g * dir;
// }

// void RigidBody::update(float delta_t) {
//     if (_freeze) {
//         return;
//     }
//     Eigen::Vector3f &translation = runtime_status.translation;
//     Eigen::Quaternionf &q = runtime_status.q;
//     // P = m * v
//     // dP/dt = F = m * a
//     // a = F / m
//     // v = a * t + v0
//     // x = a / 2 * t^2 + v0 * t + x0
//     Eigen::Vector3f v_dot = (externel_force + gravity) / _mass;
//     // v += a * delta_t
//     // x += v * delta_t
//     translation += (v_dot * delta_t / 2 + linear_velocity) * delta_t;
//     linear_velocity += v_dot * delta_t;
//     // L = I * w, I = R * Ibody * R.T
//     // dR/dt = w x R, w x = dR/dt * R.T, (w x).T = R * d(R.T)/dt
//     // dI/dt = w x R * Ibody * R.T + R * Ibody * R.T * (w x).T
//     //       = w x R * Ibody * R.T - R * Ibody * R.T * (w x)
//     //       = (w x) * I - I * (w x)
//     // dL/dt = toruqe = I * w_dot + dI/dt * w
//     //       = I * w_dot + (w x) * I * w - I * (w x) * w
//     //       = I * w_dot + (w x) * I * w - 0 = I * w_dot + (w x) * I * w
//     // w_dot = I.inverse() * (torque - (w x) * I * w), I.inverse() = R * Ibody.inverse() * R.T;
//     Eigen::Matrix3f R = q.toRotationMatrix();
//     Eigen::Matrix3f I = R * _inertia * R.transpose();
//     Eigen::Matrix3f I_inverse = R * _inertia.inverse() * R.transpose();
//     Eigen::Vector3f w_dot =
//         I_inverse * (externel_torque - Utils::euclideanCross(angular_velocity) * I * angular_velocity);
//     // q_dot = (1 / 2) * w * q;
//     Eigen::Vector3f tmp_omega = delta_t * angular_velocity / 2.0f;
//     Eigen::Quaternionf tmp_q(0.0f, tmp_omega.x(), tmp_omega.y(), tmp_omega.z());
//     Eigen::Quaternion res = tmp_q * q;
//     q = Eigen::Quaternion(q.w() + res.w(), q.x() + res.x(), q.y() + res.y(), q.z() + res.z());
//     q.normalize();
//     // w = w_dot * delta_t + w0
//     angular_velocity += delta_t * w_dot;
// }

} // namespace PhysicsEngine
} // namespace Vernon

template class Vernon::PhysicsEngine::RigidBodyBase<double>;
template class Vernon::PhysicsEngine::RigidBodyBase<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
