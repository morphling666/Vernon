#include "object.h"

namespace Vernon {

void Object::rayIntersection(const Geometry::Ray3f &ray, Geometry::RayIntersectionf &intersection) const {
    _geometries.rayIntersection(ray, intersection);
}

void Object::regionSelection(Geometry::Frustum3f &region, Geometry::ShapeRelationResult &relation,
                             std::function<bool(Geometry::ShapeRelation)> filter) const {
    _geometries.regionSelection(region, relation, filter);
}

void Object::update() {
    _center.setZero();
    Geometry::Bounds3f bounds;
    _geometries.visit([&bounds, this](auto &&geo) {
        bounds.Union(geo->bound());
        _center += geo->center();
    });
    _center /= _geometries.size();
    _bounds = std::move(bounds);
}

void ObjectGroup::packIntoGroup(const std::shared_ptr<Object> &obj) { _objects.insert(obj); }

void ObjectGroup::unpackFromGroup(const std::shared_ptr<Object> &obj) { _objects.erase(obj); }

void ObjectGroup::unpack() { _objects.clear(); }

std::vector<const Geometry::Colliders3f *> ObjectGroup::colliders() const {
    std::vector<const Geometry::Colliders3f *> clds;
    for (auto &obj : _objects) {
        if (obj->colliders().size())
            clds.emplace_back(&obj->colliders());
    }
    return clds;
}

} // namespace Vernon
