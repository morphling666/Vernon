#ifndef VERNON_FRUSTUM_H
#define VERNON_FRUSTUM_H

#include "plane.hpp"

namespace vernon::geometry {

template <typename T> struct Frustum3 {
    ShapeRelation checkRelation(const AxisAlignedBound3<T> &box) const {
        if (near_plane.checkRelation(box) == ShapeRelation::Disjoint ||
            far_plane.checkRelation(box) == ShapeRelation::Disjoint ||
            left_plane.checkRelation(box) == ShapeRelation::Disjoint ||
            right_plane.checkRelation(box) == ShapeRelation::Disjoint ||
            top_plane.checkRelation(box) == ShapeRelation::Disjoint ||
            bottom_plane.checkRelation(box) == ShapeRelation::Disjoint)
            return ShapeRelation::Disjoint;
        else if (near_plane.checkRelation(box) == ShapeRelation::Contain &&
                 far_plane.checkRelation(box) == ShapeRelation::Contain &&
                 left_plane.checkRelation(box) == ShapeRelation::Contain &&
                 right_plane.checkRelation(box) == ShapeRelation::Contain &&
                 top_plane.checkRelation(box) == ShapeRelation::Contain &&
                 bottom_plane.checkRelation(box) == ShapeRelation::Contain)
            return ShapeRelation::Contain;

        return ShapeRelation::Intersect;
    }
    ShapeRelation checkRelation(const SphereBound3<T> &sphere) const {
        if (near_plane.checkRelation(sphere) == ShapeRelation::Disjoint ||
            far_plane.checkRelation(sphere) == ShapeRelation::Disjoint ||
            left_plane.checkRelation(sphere) == ShapeRelation::Disjoint ||
            right_plane.checkRelation(sphere) == ShapeRelation::Disjoint ||
            top_plane.checkRelation(sphere) == ShapeRelation::Disjoint ||
            bottom_plane.checkRelation(sphere) == ShapeRelation::Disjoint)
            return ShapeRelation::Disjoint;
        else if (near_plane.checkRelation(sphere) == ShapeRelation::Contain &&
                 far_plane.checkRelation(sphere) == ShapeRelation::Contain &&
                 left_plane.checkRelation(sphere) == ShapeRelation::Contain &&
                 right_plane.checkRelation(sphere) == ShapeRelation::Contain &&
                 top_plane.checkRelation(sphere) == ShapeRelation::Contain &&
                 bottom_plane.checkRelation(sphere) == ShapeRelation::Contain)
            return ShapeRelation::Contain;

        return ShapeRelation::Intersect;
    }
    ShapeRelation checkRelation(const Eigen::Vector3f &position) const {
        if (near_plane.checkRelation(position) == ShapeRelation::Disjoint ||
            far_plane.checkRelation(position) == ShapeRelation::Disjoint ||
            left_plane.checkRelation(position) == ShapeRelation::Disjoint ||
            right_plane.checkRelation(position) == ShapeRelation::Disjoint ||
            top_plane.checkRelation(position) == ShapeRelation::Disjoint ||
            bottom_plane.checkRelation(position) == ShapeRelation::Disjoint)
            return ShapeRelation::Disjoint;
        else if (near_plane.checkRelation(position) == ShapeRelation::Contain &&
                 far_plane.checkRelation(position) == ShapeRelation::Contain &&
                 left_plane.checkRelation(position) == ShapeRelation::Contain &&
                 right_plane.checkRelation(position) == ShapeRelation::Contain &&
                 top_plane.checkRelation(position) == ShapeRelation::Contain &&
                 bottom_plane.checkRelation(position) == ShapeRelation::Contain)
            return ShapeRelation::Contain;

        return ShapeRelation::Intersect;
    }
    Eigen::Vector3<T> center() const {
        return (near_left_top + near_left_bottom + near_right_top + near_right_bottom + far_left_top + far_left_bottom +
                far_right_top + far_right_bottom) /
               8;
    }
    PlaneSurface<T, 3> left_plane;
    PlaneSurface<T, 3> right_plane;
    PlaneSurface<T, 3> bottom_plane;
    PlaneSurface<T, 3> top_plane;
    PlaneSurface<T, 3> near_plane;
    PlaneSurface<T, 3> far_plane;
    // eight corner position; Eigen leaves vectors uninitialized, so unset corners are zeroed here
    // near plane corner
    Eigen::Vector3<T> near_left_top{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> near_left_bottom{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> near_right_top{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> near_right_bottom{Eigen::Vector3<T>::Zero()};
    // far plane corner
    Eigen::Vector3<T> far_left_top{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> far_left_bottom{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> far_right_top{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> far_right_bottom{Eigen::Vector3<T>::Zero()};
};

using Frustum3f = Frustum3<float>;
using Frustum3d = Frustum3<double>;

using RegionSelectFunction =
    std::function<void(const Frustum3f &, ShapeRelationResult &, std::function<bool(ShapeRelation)>)>;

} // namespace vernon::geometry

#endif