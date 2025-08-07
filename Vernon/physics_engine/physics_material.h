#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

#include <Eigen/Eigen>

#include <optional>
#include <unordered_map>

namespace vernon {
namespace physics {

// standard acceleration of gravity on earth
inline constexpr double gravity_acc = 9.80665;

enum class PhysicsMaterialType { Particle, RigidBody, MultiBody, Cloth, ElasticBody, Fluid };

class PhysicsMaterial {
public:
    PhysicsMaterial(PhysicsMaterialType type);
    PhysicsMaterialType type() const;
    virtual void prepare() {}

    virtual void reset() {}
    /// \brief update current state
    virtual void updateCurrentState() {}
    /// \brief update next state after delta_t
    virtual void step(double delta_t) {}

    virtual ~PhysicsMaterial() = default;

protected:
    PhysicsMaterialType _type;
};

/// \brief physics param
struct PhysicsMaterialParam {
    // mu
    double friction_factor;
    // Voxel mesh which will have density,and elastic param
};

} // namespace physics
} // namespace vernon

#endif
