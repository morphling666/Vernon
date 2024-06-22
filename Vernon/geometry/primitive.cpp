#include "primitive.h"

namespace Vernon {
namespace Geometry {

void Primitive::translate(const Eigen::Vector3f &offset) { translateInRefFrame(offset, _frame); }

void Primitive::scale(const Eigen::Vector3f &sc) { scaleInRefFrame(sc, _frame); }

void Primitive::rotate(float angle, const Eigen::Vector3f &axis) { rotateInRefFrame(angle, axis, _frame); }

void Primitive::rotate(const Eigen::Matrix3f &rotation) { rotateInRefFrame(rotation, _frame); }

void Primitive::generalTransform(const Eigen::Matrix4f &trans) { generalTransformInRefFrame(trans, _frame); }

Primitive::~Primitive() {}

} // namespace Geometry
} // namespace Vernon
