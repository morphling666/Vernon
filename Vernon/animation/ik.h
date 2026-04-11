#ifndef VERNON_ANIMATION_IK_H
#define VERNON_ANIMATION_IK_H

#include "utils/transform.hpp"
#include <Eigen/Eigen>
#include <vector>

namespace vernon {

/// Inverse kinematics helpers for `utils::Transform3f` chains (typical bone hierarchy).
///
/// **Two-bone IK** — closed-form solution (law of cosines) for a hip–knee–ankle style
/// chain; fast and stable for legs and arms.
///
/// **CCD IK** — Cyclic Coordinate Descent (general iterative chain; common in games).

/// Two-bone IK: `joint_root` → `joint_mid` → `joint_tip` (e.g. hip, knee, ankle).
/// Rotations are applied in local space using the current bind offsets (`relativeOrigin`).
///
/// @param pole_world  Hint point that picks the bend plane (e.g. kneecap / character forward);
///                    the knee stays on the same side of the leg plane as before when possible.
/// @return false if bone lengths are degenerate or transforms are null.
bool solveTwoBoneIK(utils::Transform3f *joint_root, utils::Transform3f *joint_mid, utils::Transform3f *joint_tip,
                    const Eigen::Vector3f &target_world, const Eigen::Vector3f &pole_world, int passes = 2,
                    float epsilon = 1e-5f);

/// CCD IK: `chain[0]` is root, `chain.back()` is the end effector (its world origin is matched).
/// Joints are updated from tip toward root each sub-iteration.
///
/// @param max_iterations  Outer loop count (each full backward sweep counts toward work inside).
bool solveCcdIK(const std::vector<utils::Transform3f *> &chain_root_to_tip, const Eigen::Vector3f &target_world,
                int max_iterations = 8, float position_tolerance = 1e-3f, float epsilon = 1e-6f);

} // namespace vernon

#endif
