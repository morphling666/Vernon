#include "rigid_body.h"
using namespace Eigen;
using namespace std;

RigidBody::RigidBody() {
    mass = 10.0f;
    force.setZero();
    v.setZero();
    omega.setZero();
    q.setIdentity();
    R = q.toRotationMatrix();
    R = Eigen::Matrix3f::Identity();
    trait = RIGID_BODY;
}

RigidBody::RigidBody(Object *o, float m) {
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
    obj->get_mesh()->getVertex(init_particle);
    basicInit();
}

void RigidBody::resetStatus() {
    v.setZero();
    omega.setZero();
    force.setZero();
    q.setIdentity();
    R = Eigen::Matrix3f::Identity();
    obj->get_mesh()->updateVertex(init_particle);
    initStatus();
}

void RigidBody::initStatus() {
    if (!obj) {
        cerr << "object is not initialized" << endl;
        return;
    }
    obj->get_mesh()->getVertex(particle);
    init_particle = particle;
    Mesh *mesh = obj->get_mesh();
    x = mesh->getCentriod();
    centroid = x;
    size_t n = particle.size();
    v.setZero();
    v = Eigen::Vector3f(0.0f, 1.0f, 1.0f);
    int index = 0; // static_cast<int>(arc4random()) % n;
    Vector3f extern_force(0.0f, 100.0f, 10.0f);
    addForce(extern_force, index);
    Eigen::Vector3f graviton(0.0f, -1.0f, 0.0f);
    addGraviton(9.8, graviton);
    box.buildBox(particle);
}

void RigidBody::basicInit() {
    if (!obj) {
        cerr << "object is not initialized" << endl;
        return;
    }
    Mesh *mesh = obj->get_mesh();
    mesh->getVertex(particle);
    x = mesh->getCentriod();
    centroid = x;
    size_t n = particle.size();
    v.setZero();
    v = Eigen::Vector3f(0.0f, 1.0f, 1.0f);
    int index = 0; // static_cast<int>(arc4random()) % n;
    Vector3f extern_force(0.0f, 100.0f, 10.0f);
    addForce(extern_force, index);
    Eigen::Vector3f graviton(0.0f, -1.0f, 0.0f);
    addGraviton(9.8, graviton);
    box.buildBox(particle);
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

void RigidBody::preprocessStatus(float delt_t) {
    if (obj->is_freezed()) {
        return;
    }
    float v_decay = 0.8;
    float w_decay = 0.8;
    v += delt_t / mass * force;
    x += delt_t * v;
    torque.setZero();
    Ibody.setZero();
    float m = mass / particle.size();
    for (size_t i = 0; i < particle.size(); ++i) {
        Eigen::Vector3f ri = particle[i] - centroid;
        Ibody += m * (ri.transpose() * ri * Eigen::Matrix3f::Identity() -
                      ri * ri.transpose());
    }
    for (size_t i = 0; i < F_index.size(); ++i) {
        int index = F_index[i];
        Eigen::Vector3f ri = particle[index] - centroid;
        torque += (R * ri).cross(F[i]);
        force -= F[i];
    }
    Iinv = R * Ibody * R.transpose();
    omega += delt_t * Iinv.inverse() * torque;
    Eigen::Vector3f tmp_omega = delt_t * omega / 2.0f;
    Eigen::Quaternionf tmp_q(0.0f, tmp_omega.x(), tmp_omega.y(), tmp_omega.z());
    Eigen::Quaternion res = tmp_q * q;
    q = Eigen::Quaternion(q.w() + res.w(), q.x() + res.x(), q.y() + res.y(),
                          q.z() + res.z());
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
    for (size_t i = 0; i < particle.size(); ++i) {
        particle[i] = R * (particle[i] - centroid) + x;
    }
    centroid = x;
    obj->get_mesh()->updateVertex(particle);
}

void RigidBody::collisionHandle(PhysicalElement *pe, float delt_t) {
    if (pe->trait != RIGID_BODY)
        return;
    RigidBody *rigid = dynamic_cast<RigidBody *>(pe);
    if (obj->is_freezed() || !rigid->obj->is_colidable())
        return;
    float v_decay = 0.8;
    float w_decay = 0.8;
    Vector3f Normal(0.0f, 1.0f, 0.0f);
    int collide_index = 0;
    Vector3f collide_point(Vector3f::Zero());
    Vector3f record_point(Vector3f::Zero());
    bool is_collide = false;
    float u_T = 0.9;
    float u_N = 0.8;
    Vector3f update_x = x;
    for (size_t i = 0; i < particle.size(); ++i) {
        Vector3f tmp = R * (particle[i] - centroid);
        Vector3f tmp_pos = tmp + x;
        Vector3f tmp_v = v + omega.cross(tmp);
        if (rigid->box.isInBox(tmp_pos) && tmp_v.dot(Normal) < 0) {
            collide_point += tmp_pos;
            record_point += particle[i];
            ++collide_index;
            is_collide = true;
            //            Vector3f v_N = (tmp_v.dot(Normal)) * Normal;
            //            Vector3f v_T = tmp_v - v_N;
            //            float a = max(0.0f, 1 - u_T * (1 + u_N) *
            //            v_N.lpNorm<1>() / v_T.lpNorm<1>()); Vector3f v_N_new =
            //            -u_N * v_N; Vector3f v_T_new = a * v_T; Vector3f v_new
            //            = v_N_new + v_T_new; Matrix3f K = Matrix3f::Identity()
            //            / mass - Star(tmp) * Iinv.inverse() * Star(tmp);
            //            Vector3f impluse = K.inverse() * (v_new - tmp_v);
            //            v += impluse / mass;
            //            omega += Iinv.inverse() * tmp.cross(impluse);
            //            tmp_pos[1] = rigid.box.maxVertex[1];
            //            Vector3f p_x = tmp_pos - R * (particle[i] - centroid);
            //            if(p_x[1] > update_x[1])
            //                update_x = p_x;
        }
    }
    //    if(is_collide) {
    //        x = update_x;
    //    }
    if (is_collide) {
        collide_point /= collide_index;
        record_point /= collide_index;
        collide_point[1] = rigid->box.maxVertex[1];
        // x = collide_point - R * (record_point - centroid);

        Vector3f tmp = R * (record_point - centroid);
        Vector3f tmp_v = v + omega.cross(tmp);
        Vector3f v_N = (tmp_v.dot(Normal)) * Normal;
        Vector3f v_T = tmp_v - v_N;
        float a =
            max(0.0f, 1 - u_T * (1 + u_N) * v_N.lpNorm<1>() / v_T.lpNorm<1>());
        Vector3f v_N_new = -u_N * v_N;
        Vector3f v_T_new = a * v_T;
        Vector3f v_new = v_N_new + v_T_new;
        Matrix3f K = Matrix3f::Identity() / mass -
                     Star(tmp) * Iinv.inverse() * Star(tmp);
        Vector3f impluse = K.inverse() * (v_new - tmp_v);
        v += impluse / mass;
        omega += Iinv.inverse() * tmp.cross(impluse);
        x = centroid + (rigid->box.maxVertex[1] - collide_point[1]) *
                           (record_point - centroid).normalized();
        //        v *= v_decay;
        //        omega *= w_decay;
    }
}

void RigidBody::rigidContact(RigidBody &rigid, float delt_t) {
    if (obj->is_freezed() || !rigid.obj->is_colidable()) {
        return;
    }
    // printf("here\n");
    float v_decay = 0.8;
    float w_decay = 0.8;
    Vector3f Normal(0.0f, 1.0f, 0.0f);
    int collide_index = 0;
    Vector3f collide_point(Vector3f::Zero());
    Vector3f record_point(Vector3f::Zero());
    bool is_collide = false;
    float u_T = 0.9;
    float u_N = 0.8;
    Vector3f update_x = x;
    for (size_t i = 0; i < particle.size(); ++i) {
        Vector3f tmp = R * (particle[i] - centroid);
        Vector3f tmp_pos = tmp + x;
        Vector3f tmp_v = v + omega.cross(tmp);
        if (rigid.box.isInBox(tmp_pos) && tmp_v.dot(Normal) < 0) {
            collide_point += tmp_pos;
            record_point += particle[i];
            ++collide_index;
            is_collide = true;
            //            Vector3f v_N = (tmp_v.dot(Normal)) * Normal;
            //            Vector3f v_T = tmp_v - v_N;
            //            float a = max(0.0f, 1 - u_T * (1 + u_N) *
            //            v_N.lpNorm<1>() / v_T.lpNorm<1>()); Vector3f v_N_new =
            //            -u_N * v_N; Vector3f v_T_new = a * v_T; Vector3f v_new
            //            = v_N_new + v_T_new; Matrix3f K = Matrix3f::Identity()
            //            / mass - Star(tmp) * Iinv.inverse() * Star(tmp);
            //            Vector3f impluse = K.inverse() * (v_new - tmp_v);
            //            v += impluse / mass;
            //            omega += Iinv.inverse() * tmp.cross(impluse);
            //            tmp_pos[1] = rigid.box.maxVertex[1];
            //            Vector3f p_x = tmp_pos - R * (particle[i] - centroid);
            //            if(p_x[1] > update_x[1])
            //                update_x = p_x;
        }
    }
    //    if(is_collide) {
    //        x = update_x;
    //    }
    if (is_collide) {
        collide_point /= collide_index;
        record_point /= collide_index;
        collide_point[1] = rigid.box.maxVertex[1];
        // x = collide_point - R * (record_point - centroid);

        Vector3f tmp = R * (record_point - centroid);
        Vector3f tmp_v = v + omega.cross(tmp);
        Vector3f v_N = (tmp_v.dot(Normal)) * Normal;
        Vector3f v_T = tmp_v - v_N;
        float a =
            max(0.0f, 1 - u_T * (1 + u_N) * v_N.lpNorm<1>() / v_T.lpNorm<1>());
        Vector3f v_N_new = -u_N * v_N;
        Vector3f v_T_new = a * v_T;
        Vector3f v_new = v_N_new + v_T_new;
        Matrix3f K = Matrix3f::Identity() / mass -
                     Star(tmp) * Iinv.inverse() * Star(tmp);
        Vector3f impluse = K.inverse() * (v_new - tmp_v);
        v += impluse / mass;
        omega += Iinv.inverse() * tmp.cross(impluse);
        x = centroid + (rigid.box.maxVertex[1] - collide_point[1]) *
                           (record_point - centroid).normalized();
        //        v *= v_decay;
        //        omega *= w_decay;
    }
}
