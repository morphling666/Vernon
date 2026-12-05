#ifndef VERNON_ROBOTICS_LOCOMOTION_CONVEX_MPC_H
#define VERNON_ROBOTICS_LOCOMOTION_CONVEX_MPC_H

#include "gait.h"
#include "utils/option.hpp"
#include "utils/result.hpp"

#include <Eigen/Core>

#include <string>
#include <vector>

namespace vernon {
namespace robotics {

/// The single rigid body the MPC plans for, in world space: its orientation as roll, pitch and yaw (`R = Rz Ry Rx`),
/// its center of mass, and the world angular and linear velocities.
struct BodyState {
    Eigen::Vector3d rpy{Eigen::Vector3d::Zero()};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
};

struct ConvexMpcOptions {
    int horizon{10};
    f64 segment_time{0.03};
    f64 mass{1.0};
    /// About the center of mass, in the body's axes.
    Eigen::Matrix3d body_inertia{Eigen::Matrix3d::Identity()};
    f64 friction{0.4};
    f64 max_force{100.0};
    /// The weights of the errors of roll, pitch, yaw, position, angular and linear velocity, MIT's.
    std::array<f64, 12> weights{0.25, 0.25, 10, 2, 2, 50, 0, 0, 0.3, 0.2, 0.2, 0.1};
    /// The weight of the squared forces.
    f64 force_weight{4e-5};
};

/// What the MPC plans from: the body now, its reference for each segment after this one, the feet relative to the
/// center of mass, and whether each leg stands in each segment of the horizon, this one first.
struct ConvexMpcProblem {
    BodyState state;
    std::vector<BodyState> reference;
    LegArray<Eigen::Vector3d> feet;
    std::vector<LegArray<bool>> contacts;
};

/// MIT Cheetah-Software's convex model-predictive controller (Di Carlo et al., "Dynamic Locomotion in the MIT Cheetah 3
/// Through Convex Model-Predictive Control", IROS 2018): the body is one rigid body pushed by the ground at the feet,
/// its rotation linearized about the current yaw, so the horizon's states are affine in the forces and planning is a
/// QP over the forces alone, each in its friction pyramid. A leg in the air has no force variables.
class ConvexMpc {
public:
    explicit ConvexMpc(ConvexMpcOptions options);

    /// The ground's force on each foot through the first segment, zero on a foot in the air; an error when the
    /// problem's sizes disagree with the horizon or the QP fails.
    Result<LegArray<Eigen::Vector3d>, std::string> solve(const ConvexMpcProblem &problem) const;

    const ConvexMpcOptions &options() const { return options_; }

private:
    ConvexMpcOptions options_;
};

} // namespace robotics
} // namespace vernon

#endif
