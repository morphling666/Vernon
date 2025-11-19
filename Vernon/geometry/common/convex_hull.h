#ifndef CONVEX_HULL_H
#define CONVEX_HULL_H

#include "geometry/algorithm/quick_hull.h"

namespace vernon {
namespace geometry {

/// TODO: fix collider implementation
class ConvexHull {
public:
    ConvexHull() = default;
    ConvexHull(const ConvexHull &convex_hull);
    ConvexHull &operator=(const ConvexHull &convex_hull);

    template <typename IteratorType, typename GetFunc>
    ConvexHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        buildConvexHull(begin, end, std::forward<GetFunc>(func));
    }
    template <typename IteratorType, typename GetFunc>
    void buildConvexHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        geometry::QuickHull quick_hull(begin, end, std::forward<GetFunc>(func));
        quick_hull >> mesh_;
    }
    RayIntersectionf intersection(const Ray3f &ray);
    const geometry::NonDeformableMesh &convexHull() const { return mesh_; }

private:
    geometry::NonDeformableMesh mesh_;
};

} // namespace geometry
} // namespace vernon

#endif