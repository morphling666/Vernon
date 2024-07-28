#include "primitive.h"

namespace Vernon {
namespace Geometry {

Primitive::Primitive(const std::string &name)
    : Utils::Transformf(), _name(name), _centroid(0, 0, 0), coord_mode(Utils::WorldCoordinate),
      primitive_type(BASE_PRIMITIVE), _group(nullptr) {
    aabb.buildBox(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 0, 0));
}

void Primitive::translate(const Eigen::Vector3f &offset) { translateInRefFrame(offset, _frame); }

void Primitive::scale(const Eigen::Vector3f &sc) { scaleInRefFrame(sc, _frame); }

void Primitive::rotate(float angle, const Eigen::Vector3f &axis) { rotateInRefFrame(angle, axis, _frame); }

void Primitive::rotate(const Eigen::Matrix3f &rotation) { rotateInRefFrame(rotation, _frame); }

void Primitive::homogeneousTransform(const Eigen::Matrix4f &trans) { homogeneousTransformInRefFrame(trans, _frame); }

Primitive::~Primitive() {}

} // namespace Geometry
} // namespace Vernon
