#include "motion.h"
#include <iostream>
using namespace Eigen;
using namespace std;

void Motion::setFrame(float fps) { frame_interval = 1.0f / fps; }

void Motion::addRigidObject(Object *obj) {
    RigidBody rigid(obj);
    rigid.recordInitState();
    rigid_objects.emplace_back(rigid);
}

void Motion::reset() {
    for(int i = 0; i < rigid_objects.size(); ++i) {
        rigid_objects[i].obj->get_mesh()->updateVertex(rigid_objects[i].init_particle);
    }
}

void Motion::update() {
    for(int i = 0; i < rigid_objects.size(); ++i) {
        for(int j = 0; j < rigid_objects.size(); ++j) {
            if(i != j) {
                rigid_objects[i].rigidContact(rigid_objects[j]);
            }
        }
        rigid_objects[i].updateStatus(frame_interval);
        rigid_objects[i].obj->get_mesh()->updateVertex(rigid_objects[i].particle);
    }
}

RigidBody::RigidBody() {
    mass = 10.0f;
    force.setZero();
    v.setZero();
    omega.setZero();
    q.setIdentity();
    R = q.toRotationMatrix();
    R = Eigen::Matrix3f::Identity();
}

Matrix3f StarVector(Vector3f &v) {
    Matrix3f res;
    res << 0.0f, -v.z(), v.y(),
           v.z(), 0.0f, -v.x(),
           -v.y(), v.x(), 0.0f;
    return res;
}

RigidBody::RigidBody(Object *o, float m) {
    mass = m;
    obj = o;
    v.setZero();
    omega.setZero();
    force.setZero();
    q.setIdentity();
    R = Eigen::Matrix3f::Identity();
}

void RigidBody::recordInitState() {
    obj->get_mesh()->getVertex(init_particle);
    basicInit();
}

void RigidBody::basicInit() {
    if(!obj) {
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

void RigidBody::updateStatus(float delt_t) {
    if(obj->is_freezed()) {
        return;
    }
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
    for (size_t i = 0; i < particle.size(); ++i) {
        particle[i] = R * (particle[i] - centroid) + x;
    }
    centroid = x;
    F.clear();
    F_index.clear();
    // cout<<"after force="<<force<<endl;
}

void RigidBody::rigidContact(RigidBody &rigid) {
    if(obj->is_freezed()) {
        return;
    }
//    vector<int> contact_index;
//    Vector3f direction;
//    float epi = 0.0f;
//    float k = 10.0f;
//    for(int i = 0; i < particle.size(); ++i) {
//        if(rigid.obj->get_mesh()->sdf(particle[i]) < 0)
//            contact_index.emplace_back(i);
//    }
//    if(!contact_index.size())
//        return;
//    Vector3f point(Vector3f::Zero());
//    for(auto &index : contact_index) {
//        point += particle[index];
//    }
//    point /= contact_index.size();
//    Ray ray;
//    ray.position = point;
//    ray.direction = v;
//    float dist = rigid.box.innerIntersection(ray, direction);
//    Vector3f response_force = k * (epi - dist) * direction;
//    for(auto &index : contact_index) {
//        addForce(response_force, index);
//    }

}
