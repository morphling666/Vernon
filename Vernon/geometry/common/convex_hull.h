#ifndef CONVEX_HULL_H
#define CONVEX_HULL_H

#include "geometry/algorithm/quick_hull.h"

namespace vernon {
namespace geometry {

class ConvexHull {
public:
    ConvexHull() {}
    ConvexHull(const ConvexHull &convex_hull) { *this = convex_hull; }
    ConvexHull &operator=(const ConvexHull &convex_hull) {
        mesh = std::make_unique<geometry::PolygonMesh>(*convex_hull.mesh);
        return *this;
    }
    template <typename IteratorType, typename GetFunc>
    ConvexHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        buildConvexHull(begin, end, std::forward<GetFunc>(func));
    }
    template <typename IteratorType, typename GetFunc>
    void buildConvexHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        geometry::QuickHull quick_hull(begin, end, std::forward<GetFunc>(func));
        mesh = std::unique_ptr<geometry::PolygonMesh>(quick_hull.generate());
    }
    RayIntersectionf intersection(const Ray3f &ray);
    const geometry::PolygonMesh &convexHull() const { return *mesh; }

protected:
    std::unique_ptr<geometry::PolygonMesh> mesh;
};

} // namespace geometry
} // namespace vernon

#endif