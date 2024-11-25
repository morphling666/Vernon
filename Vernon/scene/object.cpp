#include "object.h"

namespace Vernon {

void Object::rayIntersection(const Geometry::Ray3f &ray, Geometry::RayIntersectionf &intersection) const {
    _geometries.rayIntersection(ray, intersection);
}

void Object::regionSelection(Geometry::Frustum3f &region, Geometry::ShapeRelationResult &relation,
                             std::function<bool(Geometry::ShapeRelation)> filter) const {
    _geometries.regionSelection(region, relation, filter);
}

} // namespace Vernon
