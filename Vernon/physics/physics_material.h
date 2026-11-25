#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

namespace vernon::physics {

// standard acceleration of gravity on earth
inline constexpr double gravity_acc = 9.80665;

/// \brief surface contact properties for collision response
struct ContactMaterial {
    double static_friction{0.5};
    double dynamic_friction{0.5};
    /// In meters: the torque resisting rolling, about the tangents, and spinning, about the normal, per newton of
    /// normal force. They share the sliding friction's cone, an elliptic one as MuJoCo's, so they act only where it is
    /// not 0.
    double rolling_friction{0.0};
    double torsional_friction{0.0};
    /// The ratio of the separating to the approaching normal speed of a rigid contact hitting faster than
    /// `bounce_speed`; slower or compliant contacts stay inelastic.
    double restitution{0.0};

    double contact_stiffness{0.0};
    double contact_damping{0.0};

    /// A hydroelastic shape's pressure rises by `hydroelastic_modulus` over `hydroelastic_thickness` of depth (Pa, m).
    /// Two such shapes of which one is an SDF and neither a triangle mesh touch over a pressure patch, as Drake's
    /// compliant hydroelastic contact; a modulus of 0 touches by points. `hydroelastic_dissipation` is the patch's
    /// Kelvin-Voigt time (s).
    double hydroelastic_modulus{0.0};
    double hydroelastic_thickness{0.01};
    double hydroelastic_dissipation{0.0};

    enum CombineMode { Average, Min, Max, Multiply };
    /// Combines each of the frictions.
    CombineMode friction_combine{Average};
    CombineMode restitution_combine{Average};
    /// Of two materials of different priorities, the higher's frictions and restitution are the contact's, uncombined,
    /// as MuJoCo's geom `priority`.
    int priority{0};
};

/// The approaching speed below which a contact does not bounce, in m/s (Box2D's).
inline constexpr double bounce_speed = 1.0;

} // namespace vernon::physics

#endif
