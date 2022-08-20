#include "cloth.h"
#include "rigid_body.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

Cloth::Cloth(BoundBoxType type) {
    trait = CLOTH;
    box_type = type;
}

Cloth::Cloth(Object *o, SolverType st) {
    obj = o;
    solver_type = st;
    trait = CLOTH;
}

void Cloth::initStatus() {
    if (!obj) {
        cerr << "object uninitialized" << endl;
        return;
    }
//    Mesh *mesh = obj->get_mesh();
//    mesh->getVertex(points);
//    init_points = points;
//    mesh->getEdges(edges);
//    mesh->getNeighbourEdges(edges);
//    velocity.resize(points.size(), Vector3f::Zero());
//    fixed_points.insert(0);
//    fixed_points.insert(2);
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

void Cloth::collisionHandle(PhysicalElement *pe, float delta_t) {
//    float dampling = 0.5;
//    if (pe->trait == RIGID_BODY) {
//        RigidBody *rigid = dynamic_cast<RigidBody *>(pe);
//        if (rigid->box_type == SPHERE_BOX) {
//            Vector3f centroid = rigid->sbb.getCenter();
//            float r = rigid->sbb.radius;
//            for (int i = 0; i < points.size(); ++i) {
//                if (fixed_points.find(i) == fixed_points.end() &&
//                    rigid->sbb.isInBox(points[i])) {
//                    Vector3f delta_v =
//                        (centroid + r * (points[i] - centroid).normalized() -
//                         points[i]) /
//                        delta_t;
//                    delta_v *= dampling;
//                    velocity[i] += delta_v;
//                    points[i] =
//                        centroid + r * (points[i] - centroid).normalized();
//                }
//            }
//        }
//    }
}

void Cloth::postprocessStatus() {
//    obj->get_mesh()->updateVertex(points);
}

void Cloth::resetStatus() {
//    points = init_points;
//    obj->get_mesh()->updateVertex(init_points);
//    for (int i = 0; i < points.size(); ++i)
//        velocity[i].setZero();
}

void Cloth::implicitClothSolver(float delta_t) {
    int K = 32;
    float dampling = 0.97;
    float g = 9.8;
    // elasticity = 24.0f;
    vector<Vector3f> points_bar(points.size(), Vector3f::Zero());
    for (int i = 0; i < points.size(); ++i) {
        if (fixed_points.find(i) == fixed_points.end()) {
            velocity[i] *= dampling;
            points_bar[i] = points[i] + velocity[i] * delta_t;
        }
    }
    for (int k = 0; k < K; ++k) {
        vector<Vector3f> gradient(points.size(), Vector3f::Zero());
        for (int i = 0; i < points.size(); ++i) {
            if (fixed_points.find(i) == fixed_points.end()) {
                gradient[i] =
                    mass * (points[i] - points_bar[i]) / pow(delta_t, 2.0f);
            }
        }
        for (auto &edge : edges) {
            int u = edge.u;
            int v = edge.v;
            Vector3f tmp = points[u] - points[v];
            float cur_len = tmp.lpNorm<1>();
            if (fixed_points.find(u) == fixed_points.end()) {
                gradient[u] +=
                    elasticity * (1.0f - edge.length / cur_len) * tmp;
            }
            if (fixed_points.find(v) == fixed_points.end()) {
                gradient[v] -=
                    elasticity * (1.0f - edge.length / cur_len) * tmp;
            }
        }
        for (int i = 0; i < points.size(); ++i) {
            if (fixed_points.find(i) == fixed_points.end()) {
                gradient[i] -= Vector3f(0.0f, -mass * g, 0.0f);
                points[i] -= 1.0f /
                             (mass / pow(delta_t, 2.0) + 4 * elasticity) *
                             gradient[i];
            }
        }
    }
    for (int i = 0; i < points.size(); ++i) {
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
    vector<Vector3f> forces(points.size(), Vector3f(0.0f, -mass * g, 0.0f));
    for (int i = 0; i < points.size(); ++i) {
        if (fixed_points.find(i) == fixed_points.end()) {
            // points[i] += delta_t * velocity[i];
            velocity[i] += Vector3f(0.0f, -g * delta_t, 0.0f);
            velocity[i] *= dampling;
            points[i] += delta_t * velocity[i];
        }
    }
    for (int k = 0; k < K; ++k) {
        vector<Vector3f> sum_x(points.size(), Vector3f::Zero());
        vector<int> sum_n(points.size(), 0);
        for (auto &edge : edges) {
            int u = edge.u;
            int v = edge.v;
            float len = edge.length;
            Vector3f tmp = points[u] - points[v];
            if (fixed_points.find(u) == fixed_points.end()) {
                sum_x[u] +=
                    (points[u] + points[v] + len * tmp.normalized()) / 2.0f;
                sum_n[u] += 1;
            }
            if (fixed_points.find(v) == fixed_points.end()) {
                sum_x[v] +=
                    (points[u] + points[v] - len * tmp.normalized()) / 2.0f;
                sum_n[v] += 1;
            }
        }
        for (int i = 0; i < points.size(); ++i) {
            if (fixed_points.find(i) == fixed_points.end()) {
                velocity[i] +=
                    ((a * points[i] + sum_x[i]) / (a + sum_n[i]) - points[i]) /
                    delta_t;
                points[i] = (a * points[i] + sum_x[i]) / (a + sum_n[i]);
            }
        }
    }
}

}
