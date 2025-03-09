#include "object.h"
#include "logger/logger.h"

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
    // emit event
    emit(UpdateEvent{});
}

void ObjectGroup::packIntoGroup(const std::shared_ptr<Object> &obj, bool transform_parent) {
    _objects.insert(obj);
    _bounds.Union(obj->bound());
    if (transform_parent) {
        obj->setTransformParent(this);
    }

    connect<Object::UpdateEvent>(obj.get(), this, [this](const Object::UpdateEvent &event) {
        // recalculate bounds
        buildBounds();
        emit(UpdateEvent{});
    });
    // emit event
    emit(UpdateEvent{});
}

void ObjectGroup::unpackFromGroup(const std::shared_ptr<Object> &obj) {
    _objects.erase(obj);
    buildBounds();
    obj->setTransformParent(nullptr);
    disconnect<Object::UpdateEvent>(obj.get(), this);
    // emit event
    emit(UpdateEvent{});
}

void ObjectGroup::unpack() {
    for (auto &obj : _objects) {
        obj->setTransformParent(nullptr);
        disconnect<Object::UpdateEvent>(obj.get(), this);
    }
    _objects.clear();
    // emit event
    emit(UpdateEvent{});
}

std::vector<const Geometry::Colliders3f *> ObjectGroup::colliders() const {
    std::vector<const Geometry::Colliders3f *> clds;
    for (auto &obj : _objects) {
        if (obj->colliders().size())
            clds.emplace_back(&obj->colliders());
    }
    return clds;
}

void ObjectGroup::buildBounds() {
    // recalculate bounds
    Geometry::Bounds3f bounds;
    for (auto &obj : _objects) {
        bounds.Union(obj->bound());
    }
    _bounds = std::move(bounds);
}

} // namespace Vernon
