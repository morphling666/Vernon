#include "rigid_body.h"
#include "logger/logger.h"
#include "utils/utils.h"

namespace Vernon {
namespace PhysicsEngine {

RigidBody::RigidBody() : _mass(10.0) {
    externel_force.setZero();
    externel_torque.setZero();
    linear_velocity.setZero();
    angular_velocity.setZero();
    addGraviton(Eigen::Vector3f(0, -1, 0));
    _type = RIGID_BODY;
}

RigidBody::RigidBody(const RigidBodyStatus &status) : RigidBody() { init_status = status; }

void RigidBody::reset() {
    externel_force.setZero();
    externel_torque.setZero();
    linear_velocity.setZero();
    angular_velocity.setZero();
    addGraviton(Eigen::Vector3f(0, -1, 0));
    runtime_status = init_status;
}

void RigidBody::prepare() {
    if (!_inertia.has_value()) {
        _inertia->setZero();
        float mass_per_point = _mass / init_status.points.size();
        for (auto it = init_status.points.begin(); it != init_status.points.end(); ++it) {
            Eigen::Vector3f ri = it->second - init_status.centroid;
            _inertia.value() +=
                mass_per_point * (ri.transpose() * ri * Eigen::Matrix3f::Identity() - ri * ri.transpose());
        }
    }
}

void RigidBody::addForce(const Eigen::Vector3f &f, const Eigen::Vector3f &position) {
    externel_force += f;
    externel_torque += (position - runtime_status.centroid).cross(f);
}

void RigidBody::addGraviton(const Eigen::Vector3f &dir, float g) {
    // force += _mass * g * dir;
    gravity = _mass * g * dir;
}

void RigidBody::update(float delta_t) {
    if (_freeze) {
        return;
    }
    Eigen::Vector3f &translation = runtime_status.translation;
    Eigen::Quaternionf &q = runtime_status.q;
    // P = m * v
    // dP/dt = F = m * a
    // a = F / m
    // v = a * t + v0
    // x = a / 2 * t^2 + v0 * t + x0
    Eigen::Vector3f v_dot = (externel_force + gravity) / _mass;
    // v += a * delta_t
    // x += v * delta_t
    translation += (v_dot * delta_t / 2 + linear_velocity) * delta_t;
    linear_velocity += v_dot * delta_t;
    // L = I * w, I = R * Ibody * R.T
    // dR/dt = w x R, w x = dR/dt * R.T, (w x).T = R * d(R.T)/dt
    // dI/dt = w x R * Ibody * R.T + R * Ibody * R.T * (w x).T
    //       = w x R * Ibody * R.T - R * Ibody * R.T * (w x)
    //       = (w x) * I - I * (w x)
    // dL/dt = toruqe = I * w_dot + dI/dt * w
    //       = I * w_dot + (w x) * I * w - I * (w x) * w
    //       = I * w_dot + (w x) * I * w - 0 = I * w_dot + (w x) * I * w
    // w_dot = I.inverse() * (torque - (w x) * I * w), I.inverse() = R * Ibody.inverse() * R.T;
    Eigen::Matrix3f R = q.toRotationMatrix();
    Eigen::Matrix3f I = R * _inertia.value() * R.transpose();
    Eigen::Matrix3f I_inverse = R * _inertia->inverse() * R.transpose();
    Eigen::Vector3f w_dot =
        I_inverse * (externel_torque - Utils::euclideanCross(angular_velocity) * I * angular_velocity);
    // q_dot = (1 / 2) * w * q;
    Eigen::Vector3f tmp_omega = delta_t * angular_velocity / 2.0f;
    Eigen::Quaternionf tmp_q(0.0f, tmp_omega.x(), tmp_omega.y(), tmp_omega.z());
    Eigen::Quaternion res = tmp_q * q;
    q = Eigen::Quaternion(q.w() + res.w(), q.x() + res.x(), q.y() + res.y(), q.z() + res.z());
    q.normalize();
    // w = w_dot * delta_t + w0
    angular_velocity += delta_t * w_dot;
}

void RigidBody::collide(const CollisionEvent &event, PhysicsMaterial &physics_material) {
    if (_freeze || !_colidable)
        return;
    physics_material.collide(event, *this);
}

void RigidBody::collide(const CollisionEvent &event, RigidBody &rigid_body) {
    // if (pe->type() != RIGID_BODY)
    //     return;
    // std::shared_ptr<RigidBody> rigid = std::dynamic_pointer_cast<RigidBody>(pe);
    // float v_decay = 0.8;
    // float w_decay = 0.8;
    // Eigen::Vector3f Normal(0.0f, 1.0f, 0.0f);
    // int collide_index = 0;
    // Eigen::Vector3f collide_point(Eigen::Vector3f::Zero());
    // Eigen::Vector3f record_point(Eigen::Vector3f::Zero());
    // bool is_collide = false;
    // float u_T = 0.9;
    // float u_N = 0.8;
    // Eigen::Vector3f update_x = x;
    // for (auto it = particle.begin(); it != particle.end(); ++it) {
    //     int i = it->first;
    //     Eigen::Vector3f tmp = R * (particle[i] - centroid);
    //     Eigen::Vector3f tmp_pos = tmp + x;
    //     Eigen::Vector3f tmp_v = v + omega.cross(tmp);
    //     if (rigid->aabb.isInBox(tmp_pos) && tmp_v.dot(Normal) < 0) {
    //         collide_point += tmp_pos;
    //         record_point += particle[i];
    //         ++collide_index;
    //         is_collide = true;
    //     }
    // }
    // if (is_collide) {
    //     collide_point /= collide_index;
    //     record_point /= collide_index;
    //     collide_point[1] = rigid->aabb.maxVertex()[1];
    //     // x = collide_point - R * (record_point - centroid);

    //     Eigen::Vector3f tmp = R * (record_point - centroid);
    //     Eigen::Vector3f tmp_v = v + omega.cross(tmp);
    //     Eigen::Vector3f v_N = (tmp_v.dot(Normal)) * Normal;
    //     Eigen::Vector3f v_T = tmp_v - v_N;
    //     float a = std::max(0.0f, 1 - u_T * (1 + u_N) * v_N.norm() / v_T.norm());
    //     Eigen::Vector3f v_N_new = -u_N * v_N;
    //     Eigen::Vector3f v_T_new = a * v_T;
    //     Eigen::Vector3f v_new = v_N_new + v_T_new;
    //     Eigen::Matrix3f K = Eigen::Matrix3f::Identity() / _mass - Star(tmp) * Iinv.inverse() * Star(tmp);
    //     Eigen::Vector3f impluse = K.inverse() * (v_new - tmp_v);
    //     v += impluse / _mass;
    //     omega += Iinv.inverse() * tmp.cross(impluse);
    //     x = centroid + (rigid->aabb.maxVertex()[1] - collide_point[1]) * (record_point - centroid).normalized();
    // }
}

void RigidBody::collide(const CollisionEvent &event, Cloth &cloth) {}

} // namespace PhysicsEngine
} // namespace Vernon
