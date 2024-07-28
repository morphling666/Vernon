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

void Object::addPrimitive(const std::shared_ptr<Primitive> &p, bool is_child) {
    if (!prim_offset_map.count(p.get())) {
        if (auto obj = std::dynamic_pointer_cast<Object>(p)) {
            // recursive add primitive when object type
            for (auto &prim : obj->primitives()) {
                addPrimitive(prim, is_child);
            }
        } else {
            // update center and aabb
            Eigen::Vector3f o = _centroid * _children.size();
            o += p->centroid();
            _centroid = o / _children.size();
            aabb.Union(p->axisAlignBoundBox());
            // update offset map
            prim_offset_map[p.get()] = _primitives.size();
            _primitives.emplace_back(p);
            p->setGroup(this);
            if (is_child) {
                addChild(p.get());
            }
        }
    }
}

void Object::updatePrimitive(Primitive *p) {
    if (prim_offset_map.count(p)) {
    }
}

void Object::removePrimitive(const std::shared_ptr<Primitive> &p) {
    if (prim_offset_map.count(p.get())) {
        // delete from primitive vector
        size_t pos = prim_offset_map[p.get()];
        size_t size = _primitives.size();
        if (pos != size - 1) {
            std::shared_ptr<Primitive> &last_prim = _primitives[size - 1];
            prim_offset_map[last_prim.get()] = pos;
            std::swap(_primitives[pos], _primitives[size - 1]);
        }
        prim_offset_map.erase(p.get());
        _primitives.pop_back();
        p->setGroup(nullptr);
        // update center and aabb
        _centroid.setZero();
        aabb.minVertex().setZero();
        aabb.maxVertex().setZero();
        for (auto &child : _primitives) {
            _centroid += child->centroid();
            aabb.Union(child->axisAlignBoundBox());
        }
        _centroid /= _primitives.size();
        // remove when primitive is child of transform
        removeChild(p.get());
    }
}

void Object::removeAllPrimitive() {
    for (auto &child : _primitives) {
        removeChild(child.get());
        child->setGroup(nullptr);
    }
    _centroid.setZero();
    aabb.minVertex().setZero();
    aabb.maxVertex().setZero();
    _primitives.clear();
    prim_offset_map.clear();
}

} // namespace Geometry
} // namespace Vernon
