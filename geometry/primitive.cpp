#include "primitive.h"

namespace Vernon {

void Primitive::translate(const Eigen::Vector3f &offset) {}

void Primitive::scale(const Eigen::Vector3f &sc) {}

void Primitive::rotate(float angle, const Eigen::Vector3f &axis) {}

void Primitive::rotate(const Eigen::Matrix3f &rotation) {}

void Primitive::trsTransform(const Eigen::Matrix4f &trans) {}

void Primitive::generalTransform(const Eigen::Matrix4f &trans) {}

Primitive::~Primitive() {}

} // namespace Vernon
