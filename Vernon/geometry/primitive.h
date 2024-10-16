#ifndef PRIMITIVE_H
#define PRIMITIVE_H

#include "common/view_field.h"
#include "utils/transform.hpp"

namespace Vernon {

namespace Geometry {

class Object;

enum PrimitiveType { BASE_PRIMITIVE = 0, POINT, EDGE, FACE, CURVE, SURFACE, POLYGON_MESH, PRIMITIVE_GROUP };

class Primitive : public Utils::Transform3f {
public:
    ENABLE_ALL_REFLECTION(Primitive)
    Primitive(const std::string &name = "");

    template <typename T> T &cast() { return *dynamic_cast<T *>(this); }
    template <typename T> const T &cast() const { return *dynamic_cast<T *>(this); }
    virtual std::shared_ptr<Primitive> clone() const { return std::make_shared<Primitive>(*this); }
    const std::string &name() const { return _name; }
    std::string &name() { return _name; }
    inline Utils::TransformCoordinate &coordMode() { return coord_mode; }
    inline const Utils::TransformCoordinate &coordMode() const { return coord_mode; }
    inline Eigen::Vector3f &centroid() { return _centroid; }
    inline const Eigen::Vector3f &centroid() const { return _centroid; }
    inline BoundBox3f &axisAlignBoundBox() { return aabb; }
    inline const BoundBox3f &axisAlignBoundBox() const { return aabb; }

    std::shared_ptr<Collider3f> collider() const { return _collider; }
    inline const PrimitiveType &primitiveType() const { return primitive_type; }
    void setGroup(Object *obj) { _group = obj; }
    Object *group() const { return _group; }

    Utils::Frame3f worldFrame() const { return Utils::Frame3f(_frame.origin(), Eigen::Matrix3f::Identity()); }
    Utils::Frame3f parentFrame() const {
        if (_parent) {
            return _parent->frame();
        }
        return worldFrame();
    }
    Utils::Frame3f localFrame() const { return _frame; }

    virtual void rayIntersection(const Ray3f &ray, Intersection &intersection) {}
    virtual void regionSelection(ViewField &region, SurfaceRelation &relation,
                                 std::function<bool(SurfaceRelationType)> filter) {}

    virtual ~Primitive();

protected:
    std::string _name;
    BoundBox3f aabb;
    std::shared_ptr<Collider3f> _collider;
    Eigen::Vector3f _centroid;
    Utils::TransformCoordinate coord_mode;
    PrimitiveType primitive_type;
    Object *_group;
};

struct PrimitiveIntersection : public Intersection {
    PrimitiveIntersection() : Intersection() { type = OBJECT_INTERSECTION; }
    PrimitiveIntersection(bool hit_, float step) : Intersection(hit_, step) { type = OBJECT_INTERSECTION; }
    std::string name;
};

struct SurfacePrimitiveRelation : public SurfaceRelation {
    SurfacePrimitiveRelation() : SurfaceRelation() { type = OBJECT_RELATION; }
    std::vector<std::string> names;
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
