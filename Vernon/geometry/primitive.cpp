#include "primitive.h"

namespace Vernon {
namespace Geometry {

Primitive::Primitive(std::string name) : ShapeTrait3f(std::move(name)) {}

Primitive::Primitive(const Primitive &primitive) noexcept { *this = primitive; }

Primitive::Primitive(Primitive &&primitive) noexcept { *this = std::move(primitive); }

Primitive &Primitive::operator=(const Primitive &primitive) noexcept {
    Utils::Transform3f::operator=(primitive);
    _name = primitive._name;
    _bounds = primitive._bounds;
    coord_mode = primitive.coord_mode;
    return *this;
}

Primitive &Primitive::operator=(Primitive &&primitive) noexcept {
    Utils::Transform3f::operator=(std::move(primitive));
    _name = std::move(primitive._name);
    _bounds = std::move(primitive._bounds);
    coord_mode = primitive.coord_mode;
    return *this;
}

} // namespace Geometry
} // namespace Vernon
