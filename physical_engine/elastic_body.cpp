#include "elastic_body.h"
#include "rigid_body.h"
#include "utils/utils.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

ElasticBody::ElasticBody(BoundBoxType type) {
    trait = ELASTIC_BODY;
    basic_elem = TRIANGULAR;
    box_type = type;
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
    dynamic_cast<PolygonMesh *>(obj)->getVertices(particle);
    init_particle = particle;
    int size = particle.size();
    for (auto it = particle.begin(); it != particle.end(); ++it) {
        force[it->first] = Vector3f(0.0f, -mass * gravity, 0.0f);
        velocity[it->first] = Vector3f::Zero();
    }
    faces_index = dynamic_cast<PolygonMesh *>(obj)->getFaceIndex();
    size_t faces = faces_index.size();
    cout << "p=" << size << ",f=" << faces << endl;
    for (size_t i = 0; i < faces; ++i) {
        size_t vert_size = faces_index[i].size();
        MatrixXf dim(3, vert_size - 1);
        Vector3f X0 = particle[faces_index[i][0]];
        for (size_t j = 1; j < vert_size; ++j) {
            dim.col(j - 1) = particle[faces_index[i][j]] - X0;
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
    }
}

void ElasticBody::resetStatus() {
    particle = init_particle;
    dynamic_cast<PolygonMesh *>(obj)->updateVertex(init_particle);
    for (auto it = init_particle.begin(); it != init_particle.end(); ++it) {
        int i = it->first;
        velocity[i].setZero();
        force[i] = Vector3f(0.0f, -mass * gravity, 0.0f);
    }
}

void ElasticBody::preprocessStatus(float delta_t) { StVKSolver(delta_t); }

void ElasticBody::StVKSolver(float delta_t) {
    float lambda = 1000.0;
    float miu = 1000.0f;
    switch (basic_elem) {
    case TRIANGULAR: {
        for (auto it = particle.begin(); it != particle.end(); ++it) {
            int i = it->first;
            velocity[i] += force[i] / mass * delta_t;
            particle[i] += velocity[i] * delta_t;
            force[i] = Vector3f(0.0f, -mass * gravity, 0.0f);
        }
        size_t face_size = faces_index.size();
        std::vector<Eigen::Matrix3f> F(face_size, Matrix3f::Zero());
        for (size_t i = 0; i < face_size; ++i) {
            size_t vert_size = faces_index[i].size();
            MatrixXf dim(3, vert_size - 1);
            Vector3f X0 = particle[faces_index[i][0]];
            for (size_t j = 1; j < vert_size; ++j) {
                dim.col(j - 1) = particle[faces_index[i][j]] - X0;
            }
            F[i] = dim * dim_inv[i];
            Matrix3f G = (F[i].transpose() * F[i] - Matrix3f::Identity()) / 2.0f;
            Matrix3f S = 2.0f * miu * G + lambda * G.trace() * Matrix3f::Identity();
            MatrixXf f = -A_ref[i] * F[i] * S * X_ref[i];
            Vector3f f1 = f.col(0);
            Vector3f f2 = f.col(1);
            Vector3f f0 = -f1 - f2;
            cout << "f1=" << f1 << endl;
            cout << "f2=" << f2 << endl;
            cout << "f0=" << f0 << endl;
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

void ElasticBody::postprocessStatus() { dynamic_cast<PolygonMesh *>(obj)->updateVertex(particle); }

void ElasticBody::collisionHandle(shared_ptr<PhysicalElement> &pe, float delta_t) {
    if (pe->trait == CLOTH)
        return;
    float dampling = 1.0;
    if (pe->trait == RIGID_BODY) {
        shared_ptr<RigidBody> rigid = dynamic_pointer_cast<RigidBody>(pe);
        Vector3f centroid = rigid->sbb.getCenter();
        float r = rigid->sbb.radius();
        for (size_t i = 0; i < particle.size(); ++i) {
            if (rigid->box_type == SPHERE_BOX) {
                pair<Vector3f, Vector3f> collide; // = rigid->sbb.getNormal(particle[i]);
                if (rigid->sbb.isInBox(particle[i]) && velocity[i].dot(collide.second) < 0) {
                    Vector3f delta_v = collide.first / delta_t;
                    delta_v *= dampling;
                    velocity[i] += delta_v;
                    particle[i] = centroid + r * collide.second;
                }
            } else if (rigid->box_type == AXIS_ALIGNED_BOX) {
                pair<Vector3f, Vector3f> collide; // = rigid->aabb.getNormal(particle[i]);
                if (rigid->aabb.isInBox(particle[i]) && velocity[i].dot(collide.second) < 0) {
                    Vector3f delta_v = collide.first / delta_t;
                    delta_v *= dampling;
                    velocity[i] += delta_v;
                    particle[i] += collide.first;
                    cout << "paricle=" << particle[i] << endl;
                }
            }
        }
    }
}

} // namespace Vernon
