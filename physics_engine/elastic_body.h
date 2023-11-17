#ifndef ELASTIC_BODY_H
#define ELASTIC_BODY_H

#include "geometry/mesh/mesh.h"
#include "geometry/object.h"
#include "physical_element.h"

namespace Vernon {
namespace PhysicsEngine {

enum FEMBasicElement { TRIANGULAR, QUADRILATERAL, TETRAHEDRAL };

class ElasticBody : public PhysicalElement {
public:
    ElasticBody(Utils::BoundBoxType type = Utils::AXIS_ALIGNED_BOX);
    ElasticBody(Geometry::Object *o, float m = 1.0f);
    void initStatus();
    void resetStatus();
    void preprocessStatus(float delta_t);
    void postprocessStatus();
    void collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t);
    void StVKSolver(float delta_t);
    ~ElasticBody() {}
    float mass;
    float gravity = 9.8f;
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
