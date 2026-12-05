#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

#include "utils/option.hpp"

#include <array>

namespace vernon::physics {

// standard acceleration of gravity on earth
inline constexpr double gravity_acc = 9.80665;

/// MuJoCo's soft contact constraint, in its parameters. `solimp` (dmin, dmax, width, mid, power) gives the impedance
/// d at a depth r: dmin at the surface rising to dmax at `width` along a spline through `mid` of power `power`.
/// `solref` is (timeconst, dampratio), or (-stiffness, -damping) in the direct format, giving the reference
/// acceleration's B and K. The contact's rows are MuJoCo's elliptic cone's: the normal's regularization R is
/// (1 - d) / d times its Delassus diagonal, toward the acceleration -B v - K d r, and each friction row's is R over
/// `impratio`, scaled by the squared ratio of the sliding friction to the row's, toward -B v. So the contact sinks,
/// rings, creeps and slips as the same geom does in MuJoCo.
struct SoftConstraint {
    std::array<double, 2> solref{0.02, 1.0};
    std::array<double, 5> solimp{0.9, 0.95, 0.001, 0.5, 2.0};
    /// MuJoCo's `<option impratio>`, which is the model's: the MJCF importer gives each soft geom its model's.
    double impratio{1.0};

    /// Whether MuJoCo accepts `solref`: both entries positive, or the first negative and the second not positive.
    [[nodiscard]] bool validReference() const {
        const auto [time, ratio] = solref;
        return (time > 0.0 && ratio > 0.0) || (time < 0.0 && ratio <= 0.0);
    }
    /// Whether MuJoCo accepts `solimp`: dmin and dmax in [0, 1], which the step clamps to [1e-4, 0.9999] as MuJoCo
    /// does, a width not negative, mid in (0, 1) and power at least 1.
    [[nodiscard]] bool validImpedance() const {
        const auto [dmin, dmax, width, mid, power] = solimp;
        return dmin >= 0.0 && dmin <= 1.0 && dmax >= 0.0 && dmax <= 1.0 && width >= 0.0 && mid > 0.0 && mid < 1.0 &&
               power >= 1.0;
    }
};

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
    /// A material is compliant by `contact_stiffness` or by a soft constraint, not both; neither leaves it near-rigid.
    /// Where one side of a contact has a stiffness, or the contact is hydroelastic, the spring is the contact's.
    Option<SoftConstraint> soft_constraint;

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
