#include "object.h"

namespace Vernon {
namespace Geometry {

Object::Object(const std::shared_ptr<Primitive> &shape) : Object("", shape) {}

Object::Object(const std::string &name, const std::shared_ptr<Primitive> &shape)
    : Primitive(name), _shape(shape), _colidable(false), _freeze(false) {
    if (shape) {
        _centroid = shape->centroid();
        aabb = shape->axisAlignBoundBox();
    }
    initFunction();
}

void Object::render(Scene *scene) {}

void Object::rayIntersection(const Ray3f &ray, Intersection &intersection) {
    _shape->rayIntersection(ray, intersection);
}

void Object::regionSelection(ViewField &region, SurfaceRelation &relation,
                             std::function<bool(SurfaceRelationType)> filter) {
    _shape->regionSelection(region, relation, filter);
}

void Object::translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord, int mask) {
    _shape->translateWithRefCoord(offset, ref_coord, mask);
}

void Object::rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask) {
    _shape->rotateWithRefCoord(rotation, ref_coord, mask);
}

void Object::scaleWithRefCoord(const Eigen::Vector3f &scale_factor, const Utils::Transformf &ref_coord, int mask) {
    _shape->scaleWithRefCoord(scale_factor, ref_coord, mask);
}

void Object::generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf &ref_coord, int mask) {
    _shape->generalTransformWithRefCoord(trans, ref_coord, mask);
}

} // namespace Geometry
} // namespace Vernon
