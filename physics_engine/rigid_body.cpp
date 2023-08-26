#include "rigid_body.h"
#include "logger/logger.h"

namespace Vernon {
namespace PhysicsEngine {

RigidBody::RigidBody(Utils::BoundBoxType type) {
    mass = 10.0f;
    force.setZero();
    v.setZero();
    omega.setZero();
    q.setIdentity();
    R = q.toRotationMatrix();
    R = Eigen::Matrix3f::Identity();
    trait = RIGID_BODY;
    box_type = type;
}

RigidBody::RigidBody(Geometry::Object *o, float m) {
    mass = m;
    obj = o;
    v.setZero();
    omega.setZero();
    force.setZero();
    q.setIdentity();
    R = Eigen::Matrix3f::Identity();
    trait = RIGID_BODY;
}

void RigidBody::recordInitState() {
    dynamic_cast<Geometry::PolygonMesh *>(obj)->getVertices(init_particle);
    basicInit();
}

void RigidBody::resetStatus() {
    v.setZero();
    omega.setZero();
    force.setZero();
    q.setIdentity();
    R = Eigen::Matrix3f::Identity();
    dynamic_cast<Geometry::PolygonMesh *>(obj)->updateVertex(init_particle);
    initStatus();
}

void RigidBody::initStatus() {
    if (!obj) {
        VernonLogging.getLogger("RigidBody").VWarning("object has not been initialized");
        return;
    }
    Geometry::PolygonMesh *mesh = dynamic_cast<Geometry::PolygonMesh *>(obj);
    mesh->getVertices(particle);
    init_particle = particle;
    x = mesh->getCentriod();
    centroid = x;
    size_t n = particle.size();
    v.setZero();
    v = Eigen::Vector3f(0.0f, 1.0f, 1.0f);
    //    int index = 0; // static_cast<int>(arc4random()) % n;
    //    Vector3f extern_force(0.0f, 100.0f, 10.0f);
    //    addForce(extern_force, index);
    Eigen::Vector3f graviton(0.0f, -1.0f, 0.0f);
    addGraviton(9.8, graviton);
    aabb.buildBox(particle.begin(), particle.end(), [](auto it) { return it->second; });
    sbb.buildBox(particle.begin(), particle.end(), [](auto it) { return it->second; });
}

void RigidBody::basicInit() {
    if (!obj) {
        VernonLogging.getLogger("RigidBody").VWarning("object has not been initialized");
        return;
    }
    Geometry::PolygonMesh *mesh = dynamic_cast<Geometry::PolygonMesh *>(obj);
    mesh->getVertices(particle);
    x = mesh->getCentriod();
    centroid = x;
    size_t n = particle.size();
    v.setZero();
    v = Eigen::Vector3f(0.0f, 1.0f, 1.0f);
    force.setZero();
    //    int index = 0; // static_cast<int>(arc4random()) % n;
    //    Vector3f extern_force(0.0f, 100.0f, 10.0f);
    //    addForce(extern_force, index);
    Eigen::Vector3f graviton(0.0f, -1.0f, 0.0f);
    addGraviton(9.8, graviton);
    aabb.buildBox(particle.begin(), particle.end(), [](auto it) { return it->second; });
    sbb.buildBox(particle.begin(), particle.end(), [](auto it) { return it->second; });
}

void RigidBody::setCentriod(Eigen::Vector3f &r) {
    x = r;
    centroid = r;
}

void RigidBody::addForce(Eigen::Vector3f &f, int index) {
    force += f;
    F_index.emplace_back(index);
    F.emplace_back(f);
}

void RigidBody::addGraviton(float g, Eigen::Vector3f &dir) {
    force += mass * g * dir;
    // cout<<"graviton="<<mass *g * dir<<endl;
}

Eigen::Matrix3f RigidBody::Star(Eigen::Vector3f &a) {
    Eigen::Matrix3f res;
    res << 0.0f, -a[2], a[1], a[2], 0.0f, -a[0], -a[1], a[0], 0.0f;
    return res;
}

void RigidBody::preprocessStatus(float delta_t) {
    if (obj->freeze()) {
        return;
    }
    float v_decay = 0.8;
    float w_decay = 0.8;
    v += delta_t / mass * force;
    x += delta_t * v;
    torque.setZero();
    Ibody.setZero();
    float m = mass / particle.size();
    for (auto it = particle.begin(); it != particle.end(); ++it) {
        int i = it->first;
        Eigen::Vector3f ri = particle[i] - centroid;
        Ibody += m * (ri.transpose() * ri * Eigen::Matrix3f::Identity() - ri * ri.transpose());
    }
    for (size_t i = 0; i < F_index.size(); ++i) {
        int index = F_index[i];
        Eigen::Vector3f ri = particle[index] - centroid;
        torque += (R * ri).cross(F[i]);
        force -= F[i];
    }
    Iinv = R * Ibody * R.transpose();
    omega += delta_t * Iinv.inverse() * torque;
    Eigen::Vector3f tmp_omega = delta_t * omega / 2.0f;
    Eigen::Quaternionf tmp_q(0.0f, tmp_omega.x(), tmp_omega.y(), tmp_omega.z());
    Eigen::Quaternion res = tmp_q * q;
    q = Eigen::Quaternion(q.w() + res.w(), q.x() + res.x(), q.y() + res.y(), q.z() + res.z());
    q.normalize();
    R = q.toRotationMatrix();
    // cout<<R<<endl;
    //    for (size_t i = 0; i < particle.size(); ++i) {
    //        particle[i] = R * (particle[i] - centroid) + x;
    //    }
    //    centroid = x;
    F.clear();
    F_index.clear();
    //    v *= v_decay;
    //    omega *= w_decay;
    // cout<<"after force="<<force<<endl;
}

void RigidBody::postprocessStatus() {
    for (auto it = particle.begin(); it != particle.end(); ++it) {
        int i = it->first;
        particle[i] = R * (particle[i] - centroid) + x;
    }
    centroid = x;
    dynamic_cast<Geometry::PolygonMesh *>(obj)->updateVertex(particle);
}

void RigidBody::collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t) {
    if (pe->trait != RIGID_BODY)
        return;
    std::shared_ptr<RigidBody> rigid = std::dynamic_pointer_cast<RigidBody>(pe);
    if (obj->freeze() || !rigid->obj->colidable())
        return;
    float v_decay = 0.8;
    float w_decay = 0.8;
    Eigen::Vector3f Normal(0.0f, 1.0f, 0.0f);
    int collide_index = 0;
    Eigen::Vector3f collide_point(Eigen::Vector3f::Zero());
    Eigen::Vector3f record_point(Eigen::Vector3f::Zero());
    bool is_collide = false;
    float u_T = 0.9;
    float u_N = 0.8;
    Eigen::Vector3f update_x = x;
    for (auto it = particle.begin(); it != particle.end(); ++it) {
        int i = it->first;
        Eigen::Vector3f tmp = R * (particle[i] - centroid);
        Eigen::Vector3f tmp_pos = tmp + x;
        Eigen::Vector3f tmp_v = v + omega.cross(tmp);
        if (rigid->aabb.isInBox(tmp_pos) && tmp_v.dot(Normal) < 0) {
            collide_point += tmp_pos;
            record_point += particle[i];
            ++collide_index;
            is_collide = true;
        }
    }
    if (is_collide) {
        collide_point /= collide_index;
        record_point /= collide_index;
        collide_point[1] = rigid->aabb.maxVertex[1];
        // x = collide_point - R * (record_point - centroid);

        Eigen::Vector3f tmp = R * (record_point - centroid);
        Eigen::Vector3f tmp_v = v + omega.cross(tmp);
        Eigen::Vector3f v_N = (tmp_v.dot(Normal)) * Normal;
        Eigen::Vector3f v_T = tmp_v - v_N;
        float a = std::max(0.0f, 1 - u_T * (1 + u_N) * v_N.lpNorm<1>() / v_T.lpNorm<1>());
        Eigen::Vector3f v_N_new = -u_N * v_N;
        Eigen::Vector3f v_T_new = a * v_T;
        Eigen::Vector3f v_new = v_N_new + v_T_new;
        Eigen::Matrix3f K = Eigen::Matrix3f::Identity() / mass - Star(tmp) * Iinv.inverse() * Star(tmp);
        Eigen::Vector3f impluse = K.inverse() * (v_new - tmp_v);
        v += impluse / mass;
        omega += Iinv.inverse() * tmp.cross(impluse);
        x = centroid + (rigid->aabb.maxVertex[1] - collide_point[1]) * (record_point - centroid).normalized();
    }
}

} // namespace PhysicsEngine
} // namespace Vernon
