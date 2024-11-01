#ifndef VERNON_PRIMITIVE_H
#define VERNON_PRIMITIVE_H

#include "base.h"
#include "geometry/common/collider.hpp"
#include "utils/event.h"
#include "utils/transform.hpp"

namespace Vernon {

namespace Geometry {

class Object;

enum PrimitiveType { BASE_PRIMITIVE = 0, POINT, EDGE, FACE, CURVE, SURFACE, POLYGON_MESH, PRIMITIVE_GROUP };

class Primitive : Utils::Transform3f, Utils::EventBundle {
public:
    // ENABLE_ALL_REFLECTION(Primitive)
    Primitive(std::string name = "");

    const std::string &name() const { return _name; }
    std::string &name() { return _name; }
    Utils::TransformCoordinate &coordMode() { return coord_mode; }
    Utils::TransformCoordinate coordMode() const { return coord_mode; }
    Eigen::Vector3f &center() { return _center; }
    const Eigen::Vector3f &center() const { return _center; }
    AxisAlignedBound3f &axisAlignBoundBox() { return *_bounds.get<AxisAlignedBound3f>(); }
    const AxisAlignedBound3f &axisAlignBoundBox() const { return *_bounds.get<AxisAlignedBound3f>(); }

    const Colliders3d &collider() const { return _colliders; }
    PrimitiveType primitiveType() const { return primitive_type; }
    void setGroup(Object *obj) { _group = obj; }
    Object *group() const { return _group; }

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

    virtual ~Primitive();

protected:
    std::string _name;
    Bounds3f _bounds;
    Colliders3d _colliders;
    Eigen::Vector3f _center;
    Utils::TransformCoordinate coord_mode;
    PrimitiveType primitive_type;
    // transform matrix
    Eigen::Matrix4f _model;
    Object *_group;
};

} // namespace Geometry
} // namespace Vernon

#endif