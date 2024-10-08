#ifndef RIGID_BODY_H
#define RIGID_BODY_H

#include "geometry/mesh/polygon_mesh.h"
#include "physics_material.h"

namespace Vernon {
namespace PhysicsEngine {

using UpdateObjectFunction = std::function<void(const Eigen::Vector3f &, Eigen::Quaternionf &)>;
struct RigidBodyStatus {
    // default 6 dof, 3 translate and 3 rotate
    Eigen::Vector3f translation = Eigen::Vector3f::Zero();
    Eigen::Quaternionf q = Eigen::Quaternionf::Identity();
    // init vertex set
    std::unordered_map<int, Eigen::Vector3f> points;
    Eigen::Vector3f centroid;
    Geometry::Collider3f *collder;
};

class RigidBody : public PhysicsMaterial {
public:
    RigidBody();
    RigidBody(const RigidBodyStatus &status);
    std::shared_ptr<PhysicsMaterial> clone() const override { return std::make_shared<RigidBody>(*this); }
    float &mass() { return _mass; }
    const float &mass() const { return _mass; }
    Eigen::Matrix3f &inertia() { return _inertia; }
    const Eigen::Matrix3f &inertia() const { return _inertia; }
    const Eigen::Vector3f &angularVelocity() const { return angular_velocity; }
    const Eigen::Vector3f &linearVelocity() const { return linear_velocity; }

    void prepare() override;
    void addForce(const Eigen::Vector3f &f, const Eigen::Vector3f &position);
    void addGraviton(const Eigen::Vector3f &dir, float g = 9.8);
    void update(float delta_t) override;
    void reset() override;
    void collide(const CollisionEvent &event, PhysicsMaterial &physics_material) override;
    void collide(const CollisionEvent &event, RigidBody &rigid_body) override;
    void collide(const CollisionEvent &event, Cloth &cloth) override;
    ~RigidBody() {}

protected:
    float _mass;
    RigidBodyStatus init_status;
    RigidBodyStatus runtime_status;

    // std::optional<Eigen::Matrix3f> _inertia;
    Eigen::Matrix3f _inertia;
    // [w, v]
    Eigen::Vector3f angular_velocity;
    Eigen::Vector3f linear_velocity;
    // default 6 dof, 3 translate and 3 rotate
    // Eigen::Vector3f translation;
    // Eigen::Quaternionf q;

    Eigen::Vector3f gravity;
    // external force
    Eigen::Vector3f externel_torque;
    Eigen::Vector3f externel_force;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
