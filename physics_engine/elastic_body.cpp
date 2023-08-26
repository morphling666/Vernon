#include "elastic_body.h"
#include "logger/logger.h"
#include "rigid_body.h"
#include "utils/utils.h"

namespace Vernon {
namespace PhysicsEngine {

ElasticBody::ElasticBody(Utils::BoundBoxType type) {
    trait = ELASTIC_BODY;
    basic_elem = TRIANGULAR;
    box_type = type;
}

ElasticBody::ElasticBody(Geometry::Object *o, float m) {
    obj = o;
    mass = m;
    trait = ELASTIC_BODY;
    basic_elem = TRIANGULAR;
}

void ElasticBody::initStatus() {
    if (!obj) {
        VernonLogging.getLogger("ElasticBody").VWarning("object has not been initialized");
        return;
    }
    dynamic_cast<Geometry::PolygonMesh *>(obj)->getVertices(particle);
    init_particle = particle;
    int size = particle.size();
    for (auto it = particle.begin(); it != particle.end(); ++it) {
        force[it->first] = Eigen::Vector3f(0.0f, -mass * gravity, 0.0f);
        velocity[it->first] = Eigen::Vector3f::Zero();
    }
    faces_index = dynamic_cast<Geometry::PolygonMesh *>(obj)->getFaceIndex();
    size_t faces = faces_index.size();
    for (size_t i = 0; i < faces; ++i) {
        size_t vert_size = faces_index[i].size();
        Eigen::MatrixXf dim(3, vert_size - 1);
        Eigen::Vector3f X0 = particle[faces_index[i][0]];
        for (size_t j = 1; j < vert_size; ++j) {
            dim.col(j - 1) = particle[faces_index[i][j]] - X0;
        }
        Eigen::Vector3f e10 = particle[faces_index[i][1]] - X0;
        Eigen::Vector3f e20 = particle[faces_index[i][2]] - X0;
        Eigen::MatrixXf X(3, 2);
        X.col(0) = e10;
        X.col(1) = e20;
        float area = e10.cross(e20).lpNorm<1>() / 2.0f;
        A_ref.emplace_back(area);
        dim_inv.emplace_back(Utils::pinv(dim));
        X_ref.emplace_back(X);
    }
}

void ElasticBody::resetStatus() {
    particle = init_particle;
    dynamic_cast<Geometry::PolygonMesh *>(obj)->updateVertex(init_particle);
    for (auto it = init_particle.begin(); it != init_particle.end(); ++it) {
        int i = it->first;
        velocity[i].setZero();
        force[i] = Eigen::Vector3f(0.0f, -mass * gravity, 0.0f);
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
            force[i] = Eigen::Vector3f(0.0f, -mass * gravity, 0.0f);
        }
        size_t face_size = faces_index.size();
        std::vector<Eigen::Matrix3f> F(face_size, Eigen::Matrix3f::Zero());
        for (size_t i = 0; i < face_size; ++i) {
            size_t vert_size = faces_index[i].size();
            Eigen::MatrixXf dim(3, vert_size - 1);
            Eigen::Vector3f X0 = particle[faces_index[i][0]];
            for (size_t j = 1; j < vert_size; ++j) {
                dim.col(j - 1) = particle[faces_index[i][j]] - X0;
            }
            F[i] = dim * dim_inv[i];
            Eigen::Matrix3f G = (F[i].transpose() * F[i] - Eigen::Matrix3f::Identity()) / 2.0f;
            Eigen::Matrix3f S = 2.0f * miu * G + lambda * G.trace() * Eigen::Matrix3f::Identity();
            Eigen::MatrixXf f = -A_ref[i] * F[i] * S * X_ref[i];
            Eigen::Vector3f f1 = f.col(0);
            Eigen::Vector3f f2 = f.col(1);
            Eigen::Vector3f f0 = -f1 - f2;
            VernonLogging.getLogger("ElasticBody").VDebug("f0={},f1={},f2={}", f0, f1, f2);
            force[particle[i][0]] += f0;
            force[particle[i][1]] += f1;
            force[particle[i][2]] += f2;
        }
        break;
    }
    case QUADRILATERAL:
    case TETRAHEDRAL:
    default:
        VernonLogging.getLogger("ElasticBody").VWarning("Unknown FEM simulation elements");
    }
}

void ElasticBody::postprocessStatus() { dynamic_cast<Geometry::PolygonMesh *>(obj)->updateVertex(particle); }

void ElasticBody::collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t) {
    if (pe->trait == CLOTH)
        return;
    float dampling = 1.0;
    if (pe->trait == RIGID_BODY) {
        std::shared_ptr<RigidBody> rigid = std::dynamic_pointer_cast<RigidBody>(pe);
        Eigen::Vector3f centroid = rigid->sbb.getCenter();
        float r = rigid->sbb.radius();
        for (size_t i = 0; i < particle.size(); ++i) {
            if (rigid->box_type == Utils::SPHERE_BOX) {
                std::pair<Eigen::Vector3f, Eigen::Vector3f> collide; // = rigid->sbb.getNormal(particle[i]);
                if (rigid->sbb.isInBox(particle[i]) && velocity[i].dot(collide.second) < 0) {
                    Eigen::Vector3f delta_v = collide.first / delta_t;
                    delta_v *= dampling;
                    velocity[i] += delta_v;
                    particle[i] = centroid + r * collide.second;
                }
            } else if (rigid->box_type == Utils::AXIS_ALIGNED_BOX) {
                std::pair<Eigen::Vector3f, Eigen::Vector3f> collide; // = rigid->aabb.getNormal(particle[i]);
                if (rigid->aabb.isInBox(particle[i]) && velocity[i].dot(collide.second) < 0) {
                    Eigen::Vector3f delta_v = collide.first / delta_t;
                    delta_v *= dampling;
                    velocity[i] += delta_v;
                    particle[i] += collide.first;
                }
            }
        }
    }
}

} // namespace PhysicsEngine
} // namespace Vernon
