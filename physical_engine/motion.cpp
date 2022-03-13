#include "motion.h"
#include <iostream>
using namespace Eigen;
using namespace std;

void Motion::setFrame(float delat_t) { frame_interval = delat_t; }

void Motion::setMesh(Mesh *ms) {
    mesh = ms;
    mesh->getVertex(points);
    rigid.init(points, mesh->getCentriod());
}

void Motion::update() {
    rigid.updateStatus(frame_interval);
    mesh->updateVertex(rigid.particle);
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

RigidBody::RigidBody(float m, Eigen::Vector3f &points) {
    mass = m;
    x = points;
    v.setZero();
    omega.setZero();
    force.setZero();
    q.setIdentity();
    R = Eigen::Matrix3f::Identity();
}

void RigidBody::init(std::vector<Eigen::Vector3f> &points, Eigen::Vector3f &r) {
    particle = points;
    x = r;
    centroid = r;
    size_t n = points.size();
    v.setZero();
    v = Eigen::Vector3f(0.0f, 1.0f, 1.0f);
    int index = 0; // static_cast<int>(arc4random()) % n;
    Vector3f extern_force(0.0f, 100.0f, 10.0f);
    addForce(extern_force, index);
    Eigen::Vector3f graviton(0.0f, -1.0f, 0.0f);
    addGraviton(9.8, graviton);
    // cout<<q.toRotationMatrix()<<endl;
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
