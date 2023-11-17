#include "primitive.h"

namespace Vernon {

void Primitive::translate(const Eigen::Vector3f &offset) { translateWithRefCoord(offset, Utils::Transform()); }

void Primitive::scale(const Eigen::Vector3f &sc) { scaleWithRefCoord(sc, Utils::Transform()); }

void Primitive::rotate(float angle, const Eigen::Vector3f &axis) {
    rotateWithRefCoord(angle, axis, Utils::Transform());
}

void Primitive::rotate(const Eigen::Matrix3f &rotation) { rotateWithRefCoord(rotation, Utils::Transform()); }

void Primitive::generalTransform(const Eigen::Matrix4f &trans) {
    generalTransformWithRefCoord(trans, Utils::Transform());
}

Primitive::~Primitive() {}

} // namespace Vernon
