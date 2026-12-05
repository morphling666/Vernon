#ifndef VERNON_GEOMETRY_COMMON_CLOSEST_POINT_HPP
#define VERNON_GEOMETRY_COMMON_CLOSEST_POINT_HPP

#include "utils/types.h"

#include <Eigen/Eigen>

#include <algorithm>

namespace vernon::geometry {

/// \brief the point of triangle (a, b, c) closest to `p`, by Ericson's Voronoi regions ("Real-Time Collision
/// Detection" 5.1.5)
inline Eigen::Vector3d closestPointOnTriangle(const Eigen::Vector3d &p, const Eigen::Vector3d &a,
                                              const Eigen::Vector3d &b, const Eigen::Vector3d &c) {
    const Eigen::Vector3d ab = b - a;
    const Eigen::Vector3d ac = c - a;
    const Eigen::Vector3d ap = p - a;
    const f64 d1 = ab.dot(ap);
    const f64 d2 = ac.dot(ap);
    if (d1 <= 0 && d2 <= 0) {
        return a;
    }
    const Eigen::Vector3d bp = p - b;
    const f64 d3 = ab.dot(bp);
    const f64 d4 = ac.dot(bp);
    if (d3 >= 0 && d4 <= d3) {
        return b;
    }
    const f64 vc = (d1 * d4) - (d3 * d2);
    if (vc <= 0 && d1 >= 0 && d3 <= 0) {
        return a + (ab * (d1 / (d1 - d3)));
    }
    const Eigen::Vector3d cp = p - c;
    const f64 d5 = ab.dot(cp);
    const f64 d6 = ac.dot(cp);
    if (d6 >= 0 && d5 <= d6) {
        return c;
    }
    const f64 vb = (d5 * d2) - (d1 * d6);
    if (vb <= 0 && d2 >= 0 && d6 <= 0) {
        return a + (ac * (d2 / (d2 - d6)));
    }
    const f64 va = (d3 * d6) - (d5 * d4);
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
        return b + ((c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    const f64 denominator = va + vb + vc;
    return a + (ab * (vb / denominator)) + (ac * (vc / denominator));
}

/// \brief the parameter in [0, 1] of the point of segment (a, b) closest to `p`; 0 for a degenerate segment
inline f64 closestOnSegment(const Eigen::Vector3d &p, const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
    const Eigen::Vector3d ab = b - a;
    const f64 length = ab.squaredNorm();
    return length > 0.0 ? std::clamp(ab.dot(p - a) / length, 0.0, 1.0) : 0.0;
}

} // namespace vernon::geometry

#endif
