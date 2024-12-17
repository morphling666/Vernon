#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

#include <Eigen/Eigen>

#include <optional>
#include <unordered_map>

namespace Vernon {
namespace PhysicsEngine {

enum class PhysicsMaterialType { Particle, RigidBody, MultiBody, Cloth, ElasticBody, Fluid };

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
    PhysicsMaterial(PhysicsMaterialType type);
    PhysicsMaterialType type() const;
    bool collidable() const { return _collidable; }
    bool freeze() const { return _freeze; }

    bool &collidable() { return _collidable; }
    bool &freeze() { return _freeze; }
    
    virtual void prepare() {}

    virtual void reset() {}
    /// \brief update current state
    virtual void updateCurrentState() {}
    /// \brief update next state after delta_t
    virtual void step(double delta_t) {}

    virtual ~PhysicsMaterial() = default;

protected:
    PhysicsMaterialType _type;
    bool _collidable{false};
    // will be updated or not
    bool _freeze{false};
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
