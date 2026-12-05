#ifndef VERNON_FRUSTUM_H
#define VERNON_FRUSTUM_H

#include "plane.hpp"

#include <array>

namespace vernon::geometry {

/// \brief The convex volume bounded by six planes whose normals point out of it, in the order left, right, bottom,
/// top, near, far. A point is inside when it lies on no plane's positive side. Normals need not be unit length.
template <typename T> struct Frustum3 {
    using Vector = Eigen::Vector3<T>;

    /// \brief The volume a view-projection maps into the clip volume -w <= x, y <= w, 0 <= z <= w: each side plane is
    /// the sum or difference of the w row and one other row, and the near plane the z row (Gribb and Hartmann 2001).
    static Frustum3 fromViewProjection(const Eigen::Matrix4<T> &view_projection) {
        const Eigen::Vector4<T> x = view_projection.row(0);
        const Eigen::Vector4<T> y = view_projection.row(1);
        const Eigen::Vector4<T> z = view_projection.row(2);
        const Eigen::Vector4<T> w = view_projection.row(3);
        const std::array<Eigen::Vector4<T>, 6> inward{w + x, w - x, w + y, w - y, z, w - z};
        Frustum3 frustum;
        for (usize i = 0; i < inward.size(); ++i) {
            // inside where inward . (p, 1) >= 0
            frustum.planes[i].normal = -inward[i].template head<3>();
            frustum.planes[i].distance = inward[i].w();
        }
        return frustum;
    }

    /// \brief the same volume moved by `offset`
    Frustum3 translated(const Vector &offset) const {
        Frustum3 moved = *this;
        for (PlaneSurface<T, 3> &plane : moved.planes) {
            plane.distance += plane.normal.dot(offset);
        }
        return moved;
    }

    template <typename Volume> ShapeRelation checkRelation(const Volume &volume) const {
        bool contained = true;
        for (const PlaneSurface<T, 3> &plane : planes) {
            const ShapeRelation relation = plane.checkRelation(volume);
            if (relation == ShapeRelation::Disjoint) {
                return ShapeRelation::Disjoint;
            }
            contained &= relation == ShapeRelation::Contain;
        }
        return contained ? ShapeRelation::Contain : ShapeRelation::Intersect;
    }

    std::array<PlaneSurface<T, 3>, 6> planes;
};

using Frustum3f = Frustum3<float>;
using Frustum3d = Frustum3<double>;

} // namespace vernon::geometry

#endif
