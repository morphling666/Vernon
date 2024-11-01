#include "primitive.h"

namespace Vernon {
namespace Geometry {

Primitive::Primitive(std::string name)
    : Utils::Transform3f(), _name(std::move(name)), _center(0, 0, 0), coord_mode(Utils::WorldCoordinate),
      primitive_type(BASE_PRIMITIVE), _model(Eigen::Matrix4f::Identity()), _group(nullptr) {
    _bounds.emplace<AxisAlignedBound3f>();
    _bounds.emplace<SphereBound3f>();
}

Primitive::~Primitive() {}

} // namespace Geometry
} // namespace Vernon