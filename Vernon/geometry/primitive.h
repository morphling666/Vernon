#ifndef VERNON_PRIMITIVE_H
#define VERNON_PRIMITIVE_H

#include "geometry/common/frustum.hpp"
#include "reflection/reflection.h"
#include "utils/event.h"
#include "utils/transform.hpp"
#include <type_traits>

namespace Vernon {

namespace Geometry {

// define event
struct TransformUpdate {};

template <typename T, int DIM> class ShapeTrait : public Utils::Transform<T, DIM> {
    using TransformBase = Utils::Transform<T, DIM>;

public:
    ShapeTrait(std::string name = "") : TransformBase(), _name(std::move(name)), coord_mode(Utils::WorldCoordinate) {
        _bounds.template emplace<AxisAlignedBound<T, DIM>>();
        _bounds.template emplace<SphereBound<T, DIM>>();
    }

    const std::string &name() const { return _name; }
    std::string &name() { return _name; }
    Utils::TransformCoordinate &coordMode() { return coord_mode; }
    Utils::TransformCoordinate coordMode() const { return coord_mode; }

    AxisAlignedBound<T, DIM> &axisAlignBoundBox() { return *_bounds.template get<AxisAlignedBound<T, DIM>>(); }
    const AxisAlignedBound<T, DIM> &axisAlignBoundBox() const {
        return *_bounds.template get<AxisAlignedBound<T, DIM>>();
    }
    const Bounds<T, DIM> &bound() const { return _bounds; }

    Utils::Frame<T, DIM> worldFrame() const {
        return Utils::Frame<T, DIM>(TransformBase::worldOrigin(), Eigen::Matrix<T, DIM, DIM>::Identity());
    }
    Utils::Frame<T, DIM> parentFrame() const {
        if (TransformBase::_parent) {
            return TransformBase::_parent->frame();
        }
        return localFrame();
    }
    const Utils::Frame<T, DIM> &localFrame() const { return TransformBase::_frame; }

    virtual ~ShapeTrait() = default;

protected:
    std::string _name;
    Bounds<T, DIM> _bounds;
    Utils::TransformCoordinate coord_mode;
};

template <typename T> using ShapeTrait3 = ShapeTrait<T, 3>;
using ShapeTrait3f = ShapeTrait3<float>;
using ShapeTrait3d = ShapeTrait3<double>;

class Primitive : public ShapeTrait3f, public Utils::EventBundle {
public:
    ENABLE_ALL_REFLECTION(Primitive)
    Primitive(std::string name = "");
    // define copy and move because evenbundle delete all
    Primitive(const Primitive &primitive) noexcept;
    Primitive(Primitive &&primitive) noexcept;
    Primitive &operator=(const Primitive &primitive) noexcept;
    Primitive &operator=(Primitive &&primitive) noexcept;

    virtual void rayIntersection(const Ray3f &ray, RayIntersectionf &intersection) const {}
    virtual void regionSelection(Frustum3f &region, ShapeRelationResult &relation,
                                 std::function<bool(ShapeRelation)> filter) const {}

    virtual ~Primitive() = default;
};

struct PrimitiveRayIntersection : public RayIntersectionf {
    PrimitiveRayIntersection() : RayIntersectionf(), primitive(nullptr) {}
    PrimitiveRayIntersection(bool hit_, float step) : RayIntersectionf(hit_, step), primitive(nullptr) {}
    Primitive *primitive;
};

struct PrimitiveRelationResult : public ShapeRelationResult {
    PrimitiveRelationResult() : ShapeRelationResult() {}
    std::vector<Primitive *> primitives;
};

template <typename... GeometryTs> class GeometryGroup {
    using value_iter_t = typename Utils::TypeContainer<std::unique_ptr<GeometryTs>...>::iterator;
    using const_value_iter_t = typename Utils::TypeContainer<std::unique_ptr<GeometryTs>...>::const_iterator;

public:
    template <typename GeometryT, typename... Args> GeometryT *addGeometry(Args &&...args) {
        static_assert(is_any_same_v<GeometryT, GeometryTs...>, "geometry type should in types");
        auto id = _container.template insert<std::unique_ptr<GeometryT>>(
            std::make_unique<GeometryT>(std::forward<Args>(args)...));
        GeometryT *geo = _container.template get<std::unique_ptr<GeometryT>>(id).get();
        ptr_to_id[geo] = id;
        return geo;
    }
    template <typename GeometryT> void removeGeometry(GeometryT *geometry) {
        static_assert(is_any_same_v<GeometryT, GeometryTs...>, "geometry type should in types");
        auto it = ptr_to_id.find(geometry);
        if (it != ptr_to_id.end()) {
            _container.erase(it->second);
            /// TODO: update bounds here
        }
    }

    void rayIntersection(const Ray3f &ray, RayIntersectionf &intersection) const {
        for (auto &geo : _container) {
            std::visit([&](auto &&arg) { arg->rayIntersection(ray, intersection); }, geo);
        }
    }
    void regionSelection(Frustum3f &region, ShapeRelationResult &relation,
                         std::function<bool(ShapeRelation)> filter) const {
        for (auto &geo : _container) {
            std::visit([&](auto &&arg) { arg->regionSelection(region, relation, filter); }, geo);
        }
    }
    template <typename Func> void visit(Func &&func) {
        for (auto &geo : _container) {
            std::visit([&](auto &&arg) { std::forward<Func>(func)(arg.get()); }, geo);
        }
    }
    bool empty() const { return !_container.size(); }
    size_t size() const { return _container.size(); }
    // template <typename Func>
    // void visit(Func&& func) const {
    //     for (auto &geo : _container) {
    //         std::visit([&](auto &&arg) { std::forward<Func>(func)(arg); }, *geo);
    //     }
    // }
private:
    std::unordered_map<void *, int> ptr_to_id;
    Utils::TypeContainer<std::unique_ptr<GeometryTs>...> _container;
};

} // namespace Geometry

CLASS_REFLECTION(Geometry::Primitive)
FIELD_BEGIN(Primitive)
FIELD(_name, Geometry::Primitive, PROPERTY("Hint", "primitive name"), PROPERTY("Text", 100))
FIELD(_frame, Geometry::Primitive, PROPERTY("Hint", "coordinator transform"))
FIELD(coord_mode, Geometry::Primitive,
      PROPERTY("Selection Option",
               reflection::ElemList(STR(WorldCoordinate), STR(ParentCoordinate), STR(LocalCoordinate))),
      PROPERTY("Hint", "coordinator mode"))
FIELD_END
CLASS_REFLECTION_END

} // namespace Vernon

#endif
