#ifndef CLOTH_H
#define CLOTH_H

#include "basic_shape/object.h"
#include "physical_element.h"
#include "basic_shape/mesh/mesh.h"

namespace Vernon {

enum SolverType { IMPLICIT, PBD };

struct RigidBody;

class Cloth : public PhysicalElement {
public:
    Cloth(BoundBoxType type = AXIS_ALIGNED_BOX);
    Cloth(Object *o, SolverType st = IMPLICIT);
    void initStatus();
    void resetStatus();
    void preprocessStatus(float delta_t);
    void setElaticity(float k) { elasticity = k; }
    void implicitClothSolver(float delta_t);
    void PBDSolver(float delta_t);
    void collisionHandle(PhysicalElement *pe, float delta_t);
    void postprocessStatus();
    ~Cloth() {}
    Object *obj;
    float elasticity = 24.0f;
    float mass = 0.1;
    SolverType solver_type = IMPLICIT;
    std::vector<EdgePair> edges;
    std::vector<Eigen::Vector3f> points;
    std::vector<Eigen::Vector3f> init_points;
    std::vector<Eigen::Vector3f> velocity;
    std::unordered_set<int> fixed_points;
};

}

#endif
