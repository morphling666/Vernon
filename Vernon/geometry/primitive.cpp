#include "primitive.h"

namespace Vernon {
namespace Geometry {

Primitive::Primitive(const std::string &name)
    : Utils::Transform3f(), _name(name), _centroid(0, 0, 0), coord_mode(Utils::WorldCoordinate),
      primitive_type(BASE_PRIMITIVE), _group(nullptr) {
    aabb.buildBox(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 0, 0));
}

Primitive::~Primitive() {}

} // namespace Geometry
} // namespace Vernon
