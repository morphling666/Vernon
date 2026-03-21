#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

#include <Eigen/Eigen>

namespace vernon::physics {

// standard acceleration of gravity on earth
inline constexpr double gravity_acc = 9.80665;

enum class PhysicsBodyType { Particle, RigidBody, MultiBody, Cloth, ElasticBody, Fluid };

class PhysicsBody {
public:
    PhysicsBody(PhysicsBodyType type);
    [[nodiscard]] PhysicsBodyType type() const;

    virtual void prepare();

    virtual void reset();
    /// \brief update current state
    virtual void updateCurrentState();
    /// \brief update next state after delta_t
    virtual void step(double delta_t);

    virtual ~PhysicsBody() = default;

private:
    PhysicsBodyType type_;
};

/// \brief surface contact properties for collision response
struct ContactMaterial {
    double static_friction{0.5};
    double dynamic_friction{0.5};
    double rolling_friction{0.0};
    double restitution{0.3};

    double contact_stiffness{0.0};
    double contact_damping{0.0};

    enum CombineMode { Average, Min, Max, Multiply };
    CombineMode friction_combine{Average};
    CombineMode restitution_combine{Average};
};

} // namespace vernon::physics

#endif
