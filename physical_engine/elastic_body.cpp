#include "elastic_body.h"
#include "rigid_body.h"
#include "utils/utils.h"
using namespace std;
using namespace Eigen;

ElasticBody::ElasticBody() {
    trait = ELASTIC_BODY;
    basic_elem = TRIANGULAR;
}

ElasticBody::ElasticBody(Object *o, float m) {
    obj = o;
    mass = m;
    trait = ELASTIC_BODY;
    basic_elem = TRIANGULAR;
}

void ElasticBody::initStatus() {
    if (!obj) {
        cerr << "object uninitialized" << endl;
        return;
    }
    obj->get_mesh()->getVertex(particle);
    init_particle = particle;
    int size = particle.size();
    force.resize(size, Vector3f(0.0f, -mass * gravity, 0.0f));
    velocity.resize(size, Vector3f::Zero());
    faces_index = obj->get_mesh()->faces_index;
    size_t faces = faces_index.size();
    cout<<"p="<<size<<",f="<<faces<<endl;
    for(size_t i = 0; i < faces; ++i) {
        size_t vert_size = faces_index[i].size();
        MatrixXf dim(3, vert_size - 1);
        Vector3f X0 = particle[faces_index[i][0]];
        for(size_t j = 1; j < vert_size; ++j) {
            dim.col(j-1) = particle[faces_index[i][j]] - X0;
        }
        Vector3f e10 = particle[faces_index[i][1]] - X0;
        Vector3f e20 = particle[faces_index[i][2]] - X0;
        MatrixXf X(3, 2);
        X.col(0) = e10;
        X.col(1) = e20;
        float area = e10.cross(e20).lpNorm<1>() / 2.0f;
        A_ref.emplace_back(area);
        dim_inv.emplace_back(pinv(dim));
        X_ref.emplace_back(X);
        //cout<<"A="<<area<<endl;
//        cout<<"dim="<<dim_inv[i]<<endl;
//        cout<<"mult="<<dim_inv[i] * dim <<endl;
    }
//    aabb.buildBox(particle);
//    sbb.buildBox(particle);
}

void ElasticBody::resetStatus() {
    particle = init_particle;
    obj->get_mesh()->updateVertex(init_particle);
    for (int i = 0; i < init_particle.size(); ++i) {
        velocity[i].setZero();
        force[i] = Vector3f(0.0f, -mass * gravity, 0.0f);
    }
}

void ElasticBody::preprocessStatus(float delta_t) {
    StVKSolver(delta_t);
}


void ElasticBody::StVKSolver(float delta_t) {
    float lambda = 1000.0;
    float miu = 1000.0f;
    switch(basic_elem) {
    case TRIANGULAR:
    {
        for(size_t i = 0; i < particle.size(); ++i) {
            velocity[i] += force[i] / mass * delta_t;
            particle[i] += velocity[i] * delta_t;
            force[i] = Vector3f(0.0f, -mass * gravity, 0.0f);
        }
        size_t face_size = faces_index.size();
        std::vector<Eigen::Matrix3f> F(face_size, Matrix3f::Zero());
        for(size_t i = 0; i < face_size; ++i) {
            size_t vert_size = faces_index[i].size();
            MatrixXf dim(3, vert_size - 1);
            Vector3f X0 = particle[faces_index[i][0]];
            for(size_t j = 1; j < vert_size; ++j) {
                dim.col(j-1) = particle[faces_index[i][j]] - X0;
            }
            F[i] = dim * dim_inv[i];
            Matrix3f G = (F[i].transpose() * F[i] - Matrix3f::Identity()) / 2.0f;
            Matrix3f S = 2.0f * miu * G + lambda * G.trace() * Matrix3f::Identity();
            MatrixXf f = -A_ref[i] * F[i] * S * X_ref[i];
            Vector3f f1 = f.col(0);
            Vector3f f2 = f.col(1);
            Vector3f f0 = -f1 - f2;
            cout<<"f1="<<f1<<endl;
            cout<<"f2="<<f2<<endl;
            cout<<"f0="<<f0<<endl;
            force[particle[i][0]] += f0;
            force[particle[i][1]] += f1;
            force[particle[i][2]] += f2;
        }
        break;
    }
    case QUADRILATERAL:
    case TETRAHEDRAL:
    default:
        throw std::runtime_error("Unknown FEM simulation elements");
    }
}

void ElasticBody::postprocessStatus() {
    obj->get_mesh()->updateVertex(particle);
}

void ElasticBody::collisionHandle(PhysicalElement *pe, float delta_t) {
    if(pe->trait == CLOTH)
        return;
    float dampling = 1.0;
    if(pe->trait == RIGID_BODY) {
        RigidBody *rigid = dynamic_cast<RigidBody *>(pe);
        Vector3f centroid = rigid->sbb.getCenter();
        float r = rigid->sbb.radius;
        for (size_t i = 0; i < particle.size(); ++i) {
            if(rigid->box_type == SPHERE_BOX) {
                pair<Vector3f, Vector3f> collide = rigid->sbb.getNormal(particle[i]);
                if (rigid->sbb.isInBox(particle[i]) && velocity[i].dot(collide.second) < 0) {
                    Vector3f delta_v =
                        collide.first / delta_t;
                    delta_v *= dampling;
                    velocity[i] += delta_v;
                    particle[i] = centroid + r * collide.second;

                }
            } else if (rigid->box_type == AXIS_ALIGNED_BOX) {
                pair<Vector3f, Vector3f> collide = rigid->aabb.getNormal(particle[i]);
                if (rigid->aabb.isInBox(particle[i]) && velocity[i].dot(collide.second) < 0) {
                    Vector3f delta_v =
                        collide.first / delta_t;
                    delta_v *= dampling;
                    velocity[i] += delta_v;
                    particle[i] += collide.first;
                    cout<<"paricle="<<particle[i]<<endl;
                }
            }
        }
    }
}
