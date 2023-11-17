#ifndef RIGID_BODY_H
#define RIGID_BODY_H

#include "geometry/mesh/polygon_mesh.h"
#include "physical_element.h"

namespace Vernon {
namespace PhysicsEngine {

struct RigidBody : public PhysicalElement {
    RigidBody(Utils::BoundBoxType type = Utils::AXIS_ALIGNED_BOX);
    RigidBody(Geometry::Object *o, float m = 10.0f);
    void recordInitState();
    void basicInit();
    void initStatus();
    void setCentriod(Eigen::Vector3f &r);
    void addForce(Eigen::Vector3f &f, int index);
    void addGraviton(float g, Eigen::Vector3f &dir);
    Eigen::Matrix3f Star(Eigen::Vector3f &a);
    void resetStatus();
    void preprocessStatus(float delta_t);
    void postprocessStatus();
    void collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t);
    ~RigidBody() {}
    float mass;
    Eigen::Matrix3f Ibody;
    Eigen::Matrix3f IbodyInverse;
    Eigen::Vector3f x;
    Eigen::Quaternionf q;
    Eigen::Matrix3f R;
    Eigen::Vector3f P;
    Eigen::Vector3f L;
    Eigen::Vector3f centroid;
    Eigen::Matrix3f Iinv;
    Eigen::Vector3f v;
    Eigen::Vector3f omega;

    Eigen::Vector3f force;
    Eigen::Vector3f torque;
    std::vector<int> F_index;
    std::vector<Eigen::Vector3f> F;
    std::unordered_map<int, Eigen::Vector3f> particle;
    std::unordered_map<int, Eigen::Vector3f> init_particle;
    Utils::BoundBox3f aabb;
    Utils::SphereBoundBox3f sbb;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
