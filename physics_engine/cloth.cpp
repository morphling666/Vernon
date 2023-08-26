#include "cloth.h"
#include "logger/logger.h"
#include "rigid_body.h"

namespace Vernon {
namespace PhysicsEngine {

Cloth::Cloth(Utils::BoundBoxType type) {
    trait = CLOTH;
    box_type = type;
}

Cloth::Cloth(Geometry::Object *o, SolverType st) {
    obj = o;
    solver_type = st;
    trait = CLOTH;
}

void Cloth::initStatus() {
    if (!obj) {
        VernonLogging.getLogger("Cloth").VWarning("object has not been initialized");
        return;
    }
    Geometry::PolygonMesh *mesh = dynamic_cast<Geometry::PolygonMesh *>(obj);
    mesh->getVertices(points);
    init_points = points;
    mesh->getNeighbourEdges(edges);
    for (auto it = points.begin(); it != points.end(); ++it) {
        velocity[it->first] = Eigen::Vector3f::Zero();
    }
    fixed_points.insert(0);
    fixed_points.insert(2);
}

void Cloth::preprocessStatus(float delta_t) {
    solver_type = PBD;
    switch (solver_type) {
    case IMPLICIT:
        implicitClothSolver(delta_t);
        break;
    case PBD:
        PBDSolver(delta_t);
        break;
    default:
        throw std::runtime_error("Unknown cloth solver");
    }
}

void Cloth::collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t) {
    float dampling = 0.5;
    if (pe->trait == RIGID_BODY) {
        std::shared_ptr<RigidBody> rigid = std::dynamic_pointer_cast<RigidBody>(pe);
        if (rigid->box_type == Utils::SPHERE_BOX) {
            Eigen::Vector3f centroid = rigid->sbb.getCenter();
            float r = rigid->sbb.radius();
            for (auto it = points.begin(); it != points.end(); ++it) {
                int i = it->first;
                if (fixed_points.find(i) == fixed_points.end() && rigid->sbb.isInBox(points[i])) {
                    Eigen::Vector3f delta_v =
                        (centroid + r * (points[i] - centroid).normalized() - points[i]) / delta_t;
                    delta_v *= dampling;
                    velocity[i] += delta_v;
                    points[i] = centroid + r * (points[i] - centroid).normalized();
                }
            }
        }
    }
}

void Cloth::postprocessStatus() { dynamic_cast<Geometry::PolygonMesh *>(obj)->updateVertex(points); }

void Cloth::resetStatus() {
    points = init_points;
    dynamic_cast<Geometry::PolygonMesh *>(obj)->updateVertex(init_points);
    for (auto it = points.begin(); it != points.end(); ++it) {
        int i = it->first;
        velocity[i].setZero();
    }
}

void Cloth::implicitClothSolver(float delta_t) {
    int K = 32;
    float dampling = 0.97;
    float g = 9.8;
    // elasticity = 24.0f;
    std::vector<Eigen::Vector3f> points_bar(points.size(), Eigen::Vector3f::Zero());
    for (auto it = points.begin(); it != points.end(); ++it) {
        int i = it->first;
        if (fixed_points.find(i) == fixed_points.end()) {
            velocity[i] *= dampling;
            points_bar[i] = points[i] + velocity[i] * delta_t;
        }
    }
    for (int k = 0; k < K; ++k) {
        std::vector<Eigen::Vector3f> gradient(points.size(), Eigen::Vector3f::Zero());
        for (auto it = points.begin(); it != points.end(); ++it) {
            int i = it->first;
            if (fixed_points.find(i) == fixed_points.end()) {
                gradient[i] = mass * (points[i] - points_bar[i]) / pow(delta_t, 2.0f);
            }
        }
        for (auto &edge : edges) {
            int u = edge.u;
            int v = edge.v;
            Eigen::Vector3f tmp = points[u] - points[v];
            float cur_len = tmp.lpNorm<1>();
            if (fixed_points.find(u) == fixed_points.end()) {
                gradient[u] += elasticity * (1.0f - edge.length / cur_len) * tmp;
            }
            if (fixed_points.find(v) == fixed_points.end()) {
                gradient[v] -= elasticity * (1.0f - edge.length / cur_len) * tmp;
            }
        }
        for (auto it = points.begin(); it != points.end(); ++it) {
            int i = it->first;
            if (fixed_points.find(i) == fixed_points.end()) {
                gradient[i] -= Eigen::Vector3f(0.0f, -mass * g, 0.0f);
                points[i] -= 1.0f / (mass / pow(delta_t, 2.0) + 4 * elasticity) * gradient[i];
            }
        }
    }
    for (auto it = points.begin(); it != points.end(); ++it) {
        int i = it->first;
        if (fixed_points.find(i) == fixed_points.end()) {
            velocity[i] += (points[i] - points_bar[i]) / delta_t;
        }
    }
}

void Cloth::PBDSolver(float delta_t) {
    int K = 32;
    float dampling = 0.97f;
    float g = 9.8;
    float a = 0.2;
    std::vector<Eigen::Vector3f> forces(points.size(), Eigen::Vector3f(0.0f, -mass * g, 0.0f));
    for (auto it = points.begin(); it != points.end(); ++it) {
        int i = it->first;
        if (fixed_points.find(i) == fixed_points.end()) {
            // points[i] += delta_t * velocity[i];
            velocity[i] += Eigen::Vector3f(0.0f, -g * delta_t, 0.0f);
            velocity[i] *= dampling;
            points[i] += delta_t * velocity[i];
        }
    }
    for (int k = 0; k < K; ++k) {
        std::unordered_map<int, Eigen::Vector3f> sum_x;
        std::unordered_map<int, int> sum_n;
        for (auto it = points.begin(); it != points.end(); ++it) {
            int i = it->first;
            sum_x[i] = Eigen::Vector3f::Zero();
            sum_n[i] = 0;
        }
        for (auto &edge : edges) {
            int u = edge.u;
            int v = edge.v;
            float len = edge.length;
            Eigen::Vector3f tmp = points[u] - points[v];
            if (fixed_points.find(u) == fixed_points.end()) {
                sum_x[u] += (points[u] + points[v] + len * tmp.normalized()) / 2.0f;
                sum_n[u] += 1;
            }
            if (fixed_points.find(v) == fixed_points.end()) {
                sum_x[v] += (points[u] + points[v] - len * tmp.normalized()) / 2.0f;
                sum_n[v] += 1;
            }
        }
        for (auto it = points.begin(); it != points.end(); ++it) {
            int i = it->first;
            if (fixed_points.find(i) == fixed_points.end()) {
                velocity[i] += ((a * points[i] + sum_x[i]) / (a + sum_n[i]) - points[i]) / delta_t;
                points[i] = (a * points[i] + sum_x[i]) / (a + sum_n[i]);
            }
        }
    }
}

} // namespace PhysicsEngine
} // namespace Vernon
