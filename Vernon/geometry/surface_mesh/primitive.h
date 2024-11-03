#ifndef VERNON_PRIMITIVE_H
#define VERNON_PRIMITIVE_H

#include "geometry/common/bound.hpp"
#include "utils/event.h"
#include "utils/transform.hpp"

namespace Vernon {

namespace Geometry {

class Primitive : Utils::Transform3f, Utils::EventBundle {
public:
    ENABLE_ALL_REFLECTION(Primitive)
    Primitive(std::string name = "");

    const std::string &name() const { return _name; }
    std::string &name() { return _name; }
    Utils::TransformCoordinate &coordMode() { return coord_mode; }
    Utils::TransformCoordinate coordMode() const { return coord_mode; }
    Eigen::Vector3f &center() { return _center; }
    const Eigen::Vector3f &center() const { return _center; }
    AxisAlignedBound3f &axisAlignBoundBox() { return *_bounds.get<AxisAlignedBound3f>(); }
    const AxisAlignedBound3f &axisAlignBoundBox() const { return *_bounds.get<AxisAlignedBound3f>(); }
    const Bounds3f &bound() const { return _bounds; }

    Utils::Frame3f worldFrame() const { return Utils::Frame3f(_frame.origin(), Eigen::Matrix3f::Identity()); }
    Utils::Frame3f parentFrame() const {
        if (_parent) {
            return _parent->frame();
        }
        return worldFrame();
    }
    const Utils::Frame3f &localFrame() const { return _frame; }
    const Eigen::Matrix4f &model() const { return _model; }

    // virtual void rayIntersection(const Ray3f &ray, Intersection &intersection) {}
    // virtual void regionSelection(ViewField &region, SurfaceRelation &relation,
    //                              std::function<bool(SurfaceRelationType)> filter) {}

    virtual ~Primitive() = default;

protected:
    std::string _name;
    Bounds3f _bounds;
    Eigen::Vector3f _center;
    Utils::TransformCoordinate coord_mode;
    // transform matrix
    Eigen::Matrix4f _model;
};

template<typename...GeometryTs>
class GeometryGroup: public Primitive, public Utils::TypeContainer<GeometryTs...> {
    using base_t = Utils::TypeContainer<GeometryTs...>;

public:
    using GeometryId = typename base_t::ItemId;
    template <typename GeometryT, typename... Args> GeometryId addGeometry(Args &&...args) {
        GeometryId id = base_t::template insert<GeometryT>(std::forward<Args>(args)...);
        Primitive::_bounds.Union(getGeometry<GeometryT>(id).bound());
        return id;
    }
    void removeGeometry(GeometryId id) { base_t::erase(id); }
    template <typename GeometryT> GeometryT &getGeometry(GeometryId id) { return base_t::template get<GeometryT>(id); }

};

// using Geometries = GeometryGroup<Curve, SurfaceMesh, PolygonMesh, Cube, Sphere>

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