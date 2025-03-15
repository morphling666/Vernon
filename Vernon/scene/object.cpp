#include "object.h"
#include "logger/logger.h"

namespace vernon {

void Object::rayIntersection(const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) const {
    _geometries.rayIntersection(ray, intersection);
}

void Object::regionSelection(geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                             std::function<bool(geometry::ShapeRelation)> filter) const {
    _geometries.regionSelection(region, relation, filter);
}

void Object::update() {
    _center.setZero();
    geometry::Bounds3f bounds;
    _geometries.visit([&bounds, this](auto &&geo) {
        bounds.Union(geo->bound());
        _center += geo->center();
    });
    _center /= _geometries.size();
    bounds_ = std::move(bounds);
    // emit event
    emit(UpdateEvent{});
}

void ObjectGroup::packIntoGroup(const std::shared_ptr<Object> &obj, bool transform_parent) {
    _objects.insert(obj);
    bounds_.Union(obj->bound());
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

std::vector<const geometry::Colliders3f *> ObjectGroup::colliders() const {
    std::vector<const geometry::Colliders3f *> clds;
    for (auto &obj : _objects) {
        if (obj->colliders().size())
            clds.emplace_back(&obj->colliders());
    }
    return clds;
}

void ObjectGroup::buildBounds() {
    // recalculate bounds
    geometry::Bounds3f bounds;
    for (auto &obj : _objects) {
        bounds.Union(obj->bound());
    }
    bounds_ = std::move(bounds);
}

} // namespace vernon
