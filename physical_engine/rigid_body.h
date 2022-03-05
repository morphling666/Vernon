#ifndef RIGID_BODY_H
#define RIGID_BODY_H

#include "types/types.h"
#include <iostream>

struct RigidBody{
    RigidBody(){
        mass = 10.0f;
        force.setZero();
        v.setZero();
        omega.setZero();
        q.setIdentity();
        R = q.toRotationMatrix();
    }
    RigidBody(float m, Eigen::Vector3f &points){
        mass = m;
        x = points;
        v.setZero();
        omega.setZero();
        force.setZero();
        q.setIdentity();
        R = q.toRotationMatrix();
    }
    void init(std::vector<Eigen::Vector3f> &points, Eigen::Vector3f &r){
        particle = points;
        x = r;
        centroid = r;
        size_t n = points.size();
        v.setZero();
//        int index = static_cast<int>(arc4random()) % n;
//        addForce(points[index], index);
        Eigen::Vector3f graviton(0.0f, -1.0f, 0.0f);
        addGraviton(9.8, graviton);
    }
    void setCentriod(Eigen::Vector3f &r) {
        x = r;
        centroid = r;
    }
    void addForce(Eigen::Vector3f &f, int index){
        force += f;
        F_index.emplace_back(index);
        F.emplace_back(f);
    }
    void addGraviton(float g, Eigen::Vector3f &dir){
        force = mass *g * dir;
    }
    Eigen::Matrix3f Star(Eigen::Vector3f &a){
        Eigen::Matrix3f res;
        res << 0.0f, -a[2], a[1],
               a[2], 0.0f, -a[0],
               -a[1], a[0], 0.0f;
        return res;
    }
    void updateStatus(float delt_t){
        v += delt_t / mass * force;
        x += delt_t * v;
        std::cout<<v<<"then:"<<x<<std::endl;
        torque.setZero();
        Ibody.setZero();
        float m = mass / particle.size();
        for(size_t i = 0; i < F_index.size(); ++i){
            int index = F_index[i];
            Eigen::Vector3f ri = particle[index] - centroid;
            torque += (R * ri).cross(F[i]);
            Ibody += m * (ri.transpose() * ri * Eigen::Matrix3f::Identity() - ri * ri.transpose());
            force -= F[i];
        }
//        Iinv = R * Ibody * R.transpose();
//        omega += delt_t * Iinv.inverse() * torque;
//        Eigen::Vector3f tmp_omega = delt_t * omega / 2.0f;
//        Eigen::Quaternionf tmp_q(0.0f, tmp_omega.x(), tmp_omega.y(), tmp_omega.z());
//        Eigen::Quaternion res = tmp_q * q;
//        q = Eigen::Quaternion(q.w() + res.w(), q.x() + res.x(), q.y() + res.y(), q.z() + res.z());
//        q.normalize();
        R = Eigen::Matrix3f::Identity();
//        std::cout<<R<<std::endl;
        for(size_t i = 0; i < particle.size(); ++i){
            particle[i] = R * (particle[i] + (x - centroid));
            //particle[i] += delt_t * v;
        }
        centroid = x;
        F.clear();
        F_index.clear();
    }
    float mass;
    Eigen::Matrix3f Ibody;
    Eigen::Matrix3f IbodyInverse;
    Eigen::Vector3f x;
    Eigen::Quaternionf q;
    Eigen::Matrix3f R;
    Eigen::Vector3f P;
    Eigen::Vector3f L;
    Eigen::Vector3f centroid;
    Eigen::Matrix3f Iinv;
    Eigen::Vector3f v;
    Eigen::Vector3f omega;

    Eigen::Vector3f force;
    Eigen::Vector3f torque;
    std::vector<int> F_index;
    std::vector<Eigen::Vector3f> F;
    std::vector<Eigen::Vector3f> particle;
};

#endif
