#ifndef VERNON_GEOMETRY_SHAPE_H
#define VERNON_GEOMETRY_SHAPE_H

#include "geometry/common/bound.hpp"
#include <type_traits>

namespace vernon {

namespace geometry {

template <typename T, int DIM> class ShapeTrait {

public:
    ShapeTrait(std::string name = "") : name_(std::move(name)) {
        bounds_.template emplace<AxisAlignedBound<T, DIM>>();
        bounds_.template emplace<SphereBound<T, DIM>>();
    }

    [[nodiscard]] const std::string &name() const { return name_; }
    std::string &name() { return name_; }

    AxisAlignedBound<T, DIM> &axisAlignBoundBox() { return *bounds_.template get<AxisAlignedBound<T, DIM>>(); }
    const AxisAlignedBound<T, DIM> &axisAlignBoundBox() const {
        return *bounds_.template get<AxisAlignedBound<T, DIM>>();
    }
    const Bounds<T, DIM> &bound() const { return bounds_; }
    virtual ~ShapeTrait() = default;

protected:
    std::string name_;
    Bounds<T, DIM> bounds_;
};

template <typename T> using ShapeTrait3 = ShapeTrait<T, 3>;
using ShapeTrait3f = ShapeTrait3<float>;
using ShapeTrait3d = ShapeTrait3<double>;

} // namespace geometry

} // namespace vernon

#endif
