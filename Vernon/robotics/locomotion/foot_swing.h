#ifndef VERNON_ROBOTICS_LOCOMOTION_FOOT_SWING_H
#define VERNON_ROBOTICS_LOCOMOTION_FOOT_SWING_H

#include "utils/types.h"

#include <Eigen/Core>

namespace vernon {
namespace robotics {

/// Where a swinging foot should be, and how fast it should move, at a share of its swing.
struct FootTarget {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
};

/// MIT's swing: the foot eases from `start` to `end` along the cubic Bezier `3s^2 - 2s^3`, which starts and ends at
/// rest, while its height eases up by `height` over the first half and down onto `end` over the second.
inline FootTarget footSwing(const Eigen::Vector3d &start, const Eigen::Vector3d &end, f64 height, f64 phase,
                            f64 swing_time) {
    const auto ease = [](f64 s) { return s * s * (3.0 - 2.0 * s); };
    const auto rate = [](f64 s) { return 6.0 * s * (1.0 - s); };
    FootTarget target;
    target.position = start + ease(phase) * (end - start);
    target.velocity = rate(phase) * (end - start) / swing_time;
    const f64 top = start.z() + height;
    if (phase < 0.5) {
        target.position.z() = start.z() + ease(2.0 * phase) * height;
        target.velocity.z() = rate(2.0 * phase) * height * 2.0 / swing_time;
    } else {
        target.position.z() = top + ease(2.0 * phase - 1.0) * (end.z() - top);
        target.velocity.z() = rate(2.0 * phase - 1.0) * (end.z() - top) * 2.0 / swing_time;
    }
    return target;
}

} // namespace robotics
} // namespace vernon

#endif
