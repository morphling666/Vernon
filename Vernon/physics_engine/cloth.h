#ifndef CLOTH_H
#define CLOTH_H

#include "geometry/common.h"
#include "physics_material.h"

namespace Vernon {

namespace PhysicsEngine {

enum SolverType { IMPLICIT, PBD };

class Cloth : public PhysicsMaterial {
public:
    Cloth();

    void prepare() override;
    void reset() override;
    void update(float delta_t) override;
    float &elasticity() { return _elasticity; }
    float &mass() { return _mass; }
    void collide(const CollisionEvent &event, PhysicsMaterial &physics_material) override;
    void collide(const CollisionEvent &event, RigidBody &rigid_body) override;
    void collide(const CollisionEvent &event, Cloth &cloth) override;
    void postprocessStatus();
    ~Cloth() {}

protected:
    void implicitClothSolver(float delta_t);
    void PBDSolver(float delta_t);
    float _elasticity;
    float _mass;
    SolverType solver_type;
    std::vector<Geometry::EdgePair> edges;
    std::unordered_map<int, Eigen::Vector3f> points;
    std::unordered_map<int, Eigen::Vector3f> init_points;
    std::unordered_map<int, Eigen::Vector3f> velocity;
    std::unordered_set<int> fixed_points;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
