#ifndef CLOTH_H
#define CLOTH_H

#include "geometry/mesh/mesh.h"
#include "geometry/object.h"
#include "physical_element.h"

namespace Vernon {

namespace PhysicsEngine {

enum SolverType { IMPLICIT, PBD };

struct RigidBody;

class Cloth : public PhysicalElement {
public:
    Cloth(Utils::BoundBoxType type = Utils::AXIS_ALIGNED_BOX);
    Cloth(Geometry::Object *o, SolverType st = IMPLICIT);
    void initStatus();
    void resetStatus();
    void preprocessStatus(float delta_t);
    void setElaticity(float k) { elasticity = k; }
    void implicitClothSolver(float delta_t);
    void PBDSolver(float delta_t);
    void collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t);
    void postprocessStatus();
    ~Cloth() {}
    float elasticity = 24.0f;
    float mass = 0.1;
    SolverType solver_type = IMPLICIT;
    std::vector<EdgePair> edges;
    std::unordered_map<int, Eigen::Vector3f> points;
    std::unordered_map<int, Eigen::Vector3f> init_points;
    std::unordered_map<int, Eigen::Vector3f> velocity;
    std::unordered_set<int> fixed_points;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
