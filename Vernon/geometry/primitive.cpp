#include "primitive.h"

namespace Vernon {
namespace Geometry {

void Primitive::translate(const Eigen::Vector3f &offset) {
    transform.translateWithRefCoord(offset, Utils::Transformf());
}

void Primitive::scale(const Eigen::Vector3f &sc) { transform.scaleWithRefCoord(sc, Utils::Transformf()); }

void Primitive::rotate(float angle, const Eigen::Vector3f &axis) {
    transform.rotateWithRefCoord(angle, axis, Utils::Transformf());
}

void Primitive::rotate(const Eigen::Matrix3f &rotation) { transform.rotateWithRefCoord(rotation, Utils::Transformf()); }

void Primitive::generalTransform(const Eigen::Matrix4f &trans) {
    transform.generalTransformWithRefCoord(trans, Utils::Transformf());
}

Primitive::~Primitive() {}

void PrimitiveGroup::rayIntersection(const Ray3f &ray, Intersection &intersection) {}

void PrimitiveGroup::regionSelection(ViewField &region, SurfaceRelation &relation,
                                     std::function<bool(SurfaceRelationType)> filter) {}

void PrimitiveGroup::translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord,
                                           int mask) {}

void PrimitiveGroup::rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask) {

}

void PrimitiveGroup::scaleWithRefCoord(const Eigen::Vector3f &scale_factor, const Utils::Transformf &ref_coord,
                                       int mask) {}

void PrimitiveGroup::generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf &ref_coord,
                                                  int mask) {}

} // namespace Geometry
} // namespace Vernon
