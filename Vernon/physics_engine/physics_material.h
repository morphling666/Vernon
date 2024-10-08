#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

#include <eigen3/Eigen/Eigen>

#include <optional>
#include <unordered_map>

namespace Vernon {
namespace PhysicsEngine {

enum class PhysicsMaterialType { Particle, RigidBody, Cloth, ElasticBody, Fluid };
class RigidBody;
class Cloth;

struct CollisionEvent {
    Eigen::Vector3f contact_point;
    Eigen::Vector3f contact_normal;
    std::optional<Eigen::Vector3f> edge_a; // edge from A
    std::optional<Eigen::Vector3f> edge_b; // edge from B
    bool vfcontact;                        // true if vertex-face, false if edge-edge
    float contact_time;
};

class PhysicsMaterial {
public:
    PhysicsMaterial(PhysicsMaterialType type) : _type(type) {}
    PhysicsMaterialType type() const { return _type; }
    bool &colidable() { return _colidable; }
    bool &freeze() { return _freeze; }
    virtual std::shared_ptr<PhysicsMaterial> clone() const { return std::make_shared<PhysicsMaterial>(*this); }
    virtual void prepare() {}
    virtual void update(float delta_t) {}
    virtual void reset() {}
    virtual void collide(const CollisionEvent &event, PhysicsMaterial &physics_material);
    virtual void collide(const CollisionEvent &event, RigidBody &rigid_body) {}
    virtual void collide(const CollisionEvent &event, Cloth &cloth) {}
    virtual ~PhysicsMaterial() {}

protected:
    PhysicsMaterialType _type;
    bool _colidable;
    bool _freeze;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
