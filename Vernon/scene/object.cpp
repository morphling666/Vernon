#include "object.h"

namespace Vernon {
namespace Geometry {

Object::Object(const std::shared_ptr<Primitive> &primitive) : Object("", primitive) {}

Object::Object(const std::string &name, const std::shared_ptr<Primitive> &primitive)
    : Primitive(name), _colidable(false), _freeze(false) {
    if (primitive) {
        addPrimitive(primitive);
    }
}

void Object::render(Scene *scene) {}

void Object::rayIntersection(const Ray3f &ray, Intersection &intersection) {
    for (auto &child : _primitives) {
        child->rayIntersection(ray, intersection);
    }
}

void Object::regionSelection(ViewField &region, SurfaceRelation &relation,
                             std::function<bool(SurfaceRelationType)> filter) {
    for (auto &child : _primitives) {
        child->regionSelection(region, relation, filter);
    }
}

void Object::addPrimitive(const std::shared_ptr<Primitive> &p) {
    _primitives.emplace_back(p);
    Eigen::Vector3f o = _centroid * _children.size();
    addChild(p.get());
    o += p->centroid();
    _centroid = o / _children.size();
    aabb.Union(p->axisAlignBoundBox());
}

void Object::removePrimitive(const std::shared_ptr<Primitive> &p) {
    if (offset_map.count(p.get())) {
        size_t pos = offset_map[p.get()];
        size_t size = _primitives.size();
        if (pos != size - 1) {
            std::swap(_primitives[pos], _primitives[size - 1]);
        }
        _primitives.pop_back();
        removeChild(p.get());
        _centroid.setZero();
        aabb.minVertex().setZero();
        aabb.maxVertex().setZero();
        for (auto &child : _primitives) {
            _centroid += child->centroid();
            aabb.Union(child->axisAlignBoundBox());
        }
        _centroid /= _primitives.size();
    }
}

void Object::removeAllPrimitive() {
    for (auto &child : _primitives) {
        removeChild(child.get());
    }
    _centroid.setZero();
    aabb.minVertex().setZero();
    aabb.maxVertex().setZero();
    _primitives.clear();
}

} // namespace Geometry
} // namespace Vernon
