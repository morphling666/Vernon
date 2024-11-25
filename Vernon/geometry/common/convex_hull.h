#ifndef CONVEX_HULL_H
#define CONVEX_HULL_H

#include "geometry/algorithm/quick_hull.h"

namespace Vernon {
namespace Geometry {

class ConvexHull {
public:
    ConvexHull() {}
    ConvexHull(const ConvexHull &convex_hull) { *this = convex_hull; }
    ConvexHull &operator=(const ConvexHull &convex_hull) {
        mesh = std::make_unique<Geometry::PolygonMesh>(*convex_hull.mesh);
        return *this;
    }
    template <typename IteratorType, typename GetFunc>
    ConvexHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        buildConvexHull(begin, end, std::forward<GetFunc>(func));
    }
    template <typename IteratorType, typename GetFunc>
    void buildConvexHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        Geometry::QuickHull quick_hull(begin, end, std::forward<GetFunc>(func));
        mesh = std::unique_ptr<Geometry::PolygonMesh>(quick_hull.generate());
    }
    RayIntersectionf intersection(const Ray3f &ray);
    const Geometry::PolygonMesh &convexHull() const { return *mesh; }

protected:
    std::unique_ptr<Geometry::PolygonMesh> mesh;
};

} // namespace Geometry
} // namespace Vernon

#endif