#ifndef CONVEX_HULL_H
#define CONVEX_HULL_H

#include "boundbox.h"
#include "geometry/algorithm/quick_hull.h"

namespace Vernon {
namespace Geometry {

class ConvexHull : public Collider3f {
public:
    ConvexHull() { collider_type = CONVEX_HULL; }
    ConvexHull(const std::shared_ptr<PolygonMesh> &convex_mesh) {
        collider_type = CONVEX_HULL;
        mesh = convex_mesh;
    }
    ConvexHull(const ConvexHull &convex_hull) { *this = convex_hull; }
    ConvexHull &operator=(const ConvexHull &convex_hull) {
        std::shared_ptr<Primitive> prim = convex_hull.mesh->clone();
        mesh = std::make_shared<PolygonMesh>(*convex_hull.mesh);
        return *this;
    }
    template <typename IteratorType, typename GetFunc>
    ConvexHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        buildConvexHull(begin, end, std::forward<GetFunc>(func));
    }
    template <typename IteratorType, typename GetFunc>
    void buildConvexHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        Geometry::QuickHull quick_hull(begin, end, std::forward<GetFunc>(func));
        mesh = std::shared_ptr<Geometry::PolygonMesh>(quick_hull.generate());
        _center = mesh->centroid();
        collider_type = CONVEX_HULL;
    }
    Intersection intersection(const Ray3f &ray) override;
    std::shared_ptr<Geometry::PolygonMesh> convexHull() { return mesh; }
    std::shared_ptr<Collider3f> clone() const override { return std::make_shared<ConvexHull>(*this); }

protected:
    std::shared_ptr<Geometry::PolygonMesh> mesh;
};

} // namespace Geometry
} // namespace Vernon

#endif