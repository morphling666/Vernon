#include "primitive.h"

namespace vernon {
namespace geometry {

Primitive::Primitive(std::string name) : ShapeTrait3f(std::move(name)) {}

Primitive::Primitive(const Primitive &primitive) noexcept { *this = primitive; }

Primitive::Primitive(Primitive &&primitive) noexcept { *this = std::move(primitive); }

Primitive &Primitive::operator=(const Primitive &primitive) noexcept {
    utils::Transform3f::operator=(primitive);
    name_ = primitive.name_;
    bounds_ = primitive.bounds_;
    coord_mode_ = primitive.coord_mode_;
    return *this;
}

Primitive &Primitive::operator=(Primitive &&primitive) noexcept {
    utils::Transform3f::operator=(std::move(primitive));
    name_ = std::move(primitive.name_);
    bounds_ = std::move(primitive.bounds_);
    coord_mode_ = primitive.coord_mode_;
    return *this;
}

} // namespace geometry
} // namespace vernon
