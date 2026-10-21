#include "rigid_body.h"
#include "logger/logger.h"
#include "scene/object.h"
#include "utils/utils.h"

namespace vernon {
namespace physics {

template <typename T> RigidBodyBase<T>::RigidBodyBase(Object *object) : _object(object) {
    _inertia.setIdentity();
    inertia_term.setIdentity();
    // make orient as identity
    _configuration(0) = 1;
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
    return generalized_velocity.template segment<3>(0);
}

template <typename T> Eigen::Vector3<T> RigidBodyBase<T>::linearVelocity() const {
    return generalized_velocity.template segment<3>(3);
}

template <typename T> const Eigen::Vector<T, 7> &RigidBodyBase<T>::configuration() const { return _configuration; }

template <typename T> const MotionVector<T> &RigidBodyBase<T>::velocity() const { return generalized_velocity; }

template <typename T> ForceVector<T> &RigidBodyBase<T>::force() { return generalized_force; }

template <typename T> SpatialMatrix<T> RigidBodyBase<T>::calcInertiaTerm(const Eigen::Quaternion<T> &orient) const {
    SpatialMatrix<T> M{SpatialMatrix<T>::Zero()};
    Eigen::Matrix3<T> R = orient.toRotationMatrix();
    M.block(0, 0, 3, 3) = R * _inertia.block(0, 0, 3, 3) * R.transpose();
    M.block(3, 3, 3, 3) = _inertia.block(3, 3, 3, 3);
    return M;
}

template <typename T> void RigidBodyBase<T>::addForce(const Eigen::Vector3<T> &f, const Eigen::Vector3<T> &position) {
    Eigen::Vector3<T> r = position - _object->center().cast<T>();
    // toque = r x f
    Eigen::Vector3<T> torque = utils::euclideanCross<T>(r) * f;
    generalized_force.template segment<3>(0) += torque;
    generalized_force.template segment<3>(3) += f;
}

template <typename T> void RigidBodyBase<T>::updateCurrentStateImpl() {
    const MotionVector<T> &v = generalized_velocity;
    Eigen::Quaternion<T> orient(_configuration(0), _configuration(1), _configuration(2), _configuration(3));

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
    C_term.segment(0, 3) = utils::euclideanCross<T>(v.segment(0, 3)) * inertia_term.block(0, 0, 3, 3) * v.segment(0, 3);
    C_term.segment(3, 3) = -gravity * mass();
}

template <typename T> SpatialMatrix<T> RigidBodyBase<T>::inverseInertia() const {
    SpatialMatrix<T> inv_inertia = inertia_term;
    Eigen::Quaternion<T> orient(_configuration(0), _configuration(1), _configuration(2), _configuration(3));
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

RigidBody::RigidBody(Object *object) : RigidBodyBase<double>(object), PhysicsBody(PhysicsBodyType::RigidBody) {}

void RigidBody::initializeState() { updateConfiguration(generalized_velocity, _configuration); }

void RigidBody::updateCurrentState() { RigidBodyBase<double>::updateCurrentStateImpl(); }

void RigidBody::step(double delta_t) {
    generalized_accelerate = inverseInertia() * (generalized_force - C_term);
    // integration with semi-implicit Euler
    auto [next_v, next_q] = integration(generalized_accelerate * delta_t, delta_t);
    // update configuration
    updateConfiguration(next_v, next_q);
}

void RigidBody::reset() {
    generalized_force.setZero();
    _object->resetToRestFrame();
}

std::pair<MotionVectord, Eigen::Vector<double, 7>> RigidBody::integration(const MotionVectord &delta_v,
                                                                          double delta_t) {
    return integration(_configuration, generalized_velocity, delta_v, delta_t);
}

std::pair<MotionVectord, Eigen::Vector<double, 7>> RigidBody::integration(const Eigen::Vector<double, 7> &q,
                                                                          const MotionVectord &v,
                                                                          const MotionVectord &delta_v,
                                                                          double delta_t) const {

    // update velocity
    MotionVectord next_v = v + delta_v;
    Eigen::Vector<double, 7> next_q = q;
    // update displacement
    next_q.segment<3>(4) += next_v.segment<3>(3) * delta_t;
    // quaternion update
    // orient_dot = (1 / 2) * omega * orient;
    Eigen::Quaterniond orient(q(0), q(1), q(2), q(3));
    Eigen::Vector3d omega = next_v.segment<3>(0);

    Eigen::Quaterniond omega_quat(0, omega.x(), omega.y(), omega.z());
    Eigen::Quaterniond orient_dot(0.5 * (omega_quat * orient).coeffs());
    orient.coeffs() += orient_dot.coeffs() * delta_t;
    orient.normalize();

    next_q(0) = orient.w();
    next_q(1) = orient.x();
    next_q(2) = orient.y();
    next_q(3) = orient.z();

    return {next_v, next_q};
}

void RigidBody::updateConfiguration(const MotionVectord &v, const Eigen::Vector<double, 7> &q) {
    generalized_velocity = v;
    _configuration = q;

    reset();
    // calculate transform matrix
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    Eigen::Quaterniond orient(q(0), q(1), q(2), q(3));
    transform.block(0, 0, 3, 3) = orient.toRotationMatrix().cast<float>();
    transform.block(0, 3, 3, 1) = q.segment<3>(4).cast<float>();
    // only transform frame and subtree
    _object->homogeneousTransform(transform, utils::Transform3f::FrameUpdate | utils::Transform3f::SubTreeUpdate);
}

void RigidBody::inferInertiaFromGeometry() {
    // auto-gen inertia
    Eigen::Matrix3f inertia(Eigen::Matrix3f::Zero());
    double mass = _inertia(3, 3);
    _object->geometries().visitOf<MeshComponent>([&inertia, mass](const MeshComponent *geo) {
        const auto row = geo->mesh().row();
        if (!row) {
            return;
        }
        const std::vector<Eigen::Vector3f> &positions = row.unwrap().get().value.mesh->positions();
        const Eigen::Map<const Eigen::Matrix3Xf> points(positions.empty() ? nullptr : positions.front().data(), 3,
                                                        static_cast<Eigen::Index>(positions.size()));
        if (points.cols() == 0) {
            return;
        }
        const float mass_per_point = static_cast<float>(mass) / static_cast<float>(points.cols());
        const Eigen::Vector3f center = points.rowwise().mean();
        for (Eigen::Index point = 0; point < points.cols(); ++point) {
            const Eigen::Vector3f ri = points.col(point) - center;
            inertia += mass_per_point * (ri.transpose() * ri * Eigen::Matrix3f::Identity() - ri * ri.transpose());
        }
    });
    _inertia.block(0, 0, 3, 3) = inertia.cast<double>();
}

} // namespace physics
} // namespace vernon

template class vernon::physics::RigidBodyBase<double>;
template class vernon::physics::RigidBodyBase<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
