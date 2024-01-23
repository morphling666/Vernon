#ifndef ELASTIC_BODY_H
#define ELASTIC_BODY_H

#include "geometry/mesh/mesh.h"
#include "geometry/object.h"
#include "physics_material.h"

namespace Vernon {
namespace PhysicsEngine {

enum FEMBasicElement { TRIANGULAR, QUADRILATERAL, TETRAHEDRAL };

class ElasticBody : public PhysicsMaterial {
public:
    ElasticBody();
    std::shared_ptr<PhysicsMaterial> clone() const override { return std::make_shared<ElasticBody>(*this); }
    void postprocessStatus();
    void prepare() override;
    void update(float delta_t) override;
    void reset() override;
    void collide(const CollisionEvent &event, PhysicsMaterial &physics_material) override;
    void collide(const CollisionEvent &event, RigidBody &rigid_body) override;
    void collide(const CollisionEvent &event, Cloth &cloth) override;
    ~ElasticBody() {}

protected:
    void StVKSolver(float delta_t);
    float _mass;
    float _gravity = 9.8f;
    FEMBasicElement basic_elem;
    std::vector<std::vector<int>> faces_index;
    std::vector<float> A_ref;
    std::vector<Eigen::MatrixXf> dim_inv;
    std::vector<Eigen::MatrixXf> X_ref;

    std::unordered_map<int, Eigen::Vector3f> force;
    std::unordered_map<int, Eigen::Vector3f> velocity;
    std::unordered_map<int, Eigen::Vector3f> particle;
    std::unordered_map<int, Eigen::Vector3f> init_particle;
};
} // namespace PhysicsEngine
} // namespace Vernon

#endif
