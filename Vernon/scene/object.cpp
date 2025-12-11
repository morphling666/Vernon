#include "object.h"
#include "logger/logger.h"

namespace vernon {

void Object::rayIntersection(const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) const {
    geometries_.rayIntersection(ray, intersection);
}

void Object::regionSelection(const geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                             std::function<bool(geometry::ShapeRelation)> filter) const {
    geometries_.regionSelection(region, relation, filter);
}

Eigen::Vector3f Object::center() const {
    Eigen::Vector3f center(0, 0, 0);
    geometries_.visit([&](auto &&comp) { center += comp->center(); });
    auto comp_size = geometries_.size();
    if (comp_size) {
        center /= comp_size;
    }
    return center;
}

geometry::SphereBound3f Object::getSphereBound() const {
    geometry::SphereBound3f sbb;
    geometries_.visit([&](auto &&comp) { sbb.Union(comp->getSphereBound()); });
    return sbb;
}

geometry::AxisAlignedBound3f Object::getAxisAlignedBound() const {
    geometry::AxisAlignedBound3f aabb;
    geometries_.visit([&](auto &&comp) { aabb.Union(comp->getAxisAlignedBound()); });
    return aabb;
}

void Object::packIntoGroup(Object *obj, bool transform_parent) {
    objects_.insert(obj);
    if (transform_parent) {
        obj->setTransformParent(this);
    }
}

void Object::unpackFromGroup(Object *obj) {
    objects_.erase(obj);
    obj->setTransformParent(nullptr);
}

void Object::unpack() {
    for (auto &obj : objects_) {
        obj->setTransformParent(nullptr);
    }
    objects_.clear();
}

} // namespace vernon
