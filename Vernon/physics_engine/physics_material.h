#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

namespace vernon::physics {

// standard acceleration of gravity on earth
inline constexpr double gravity_acc = 9.80665;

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
