#ifndef PRIMITIVE_H
#define PRIMITIVE_H

#include "common/view_field.h"
#include "utils/transform.h"

namespace Vernon {

class Scene;
namespace Geometry {

enum PrimitiveType { BASE_PRIMITIVE = 0, POINT, EDGE, FACE, CURVE, SURFACE, POLYGON_MESH, PRIMITIVE_GROUP };

class Primitive : public Utils::Transformf {
public:
    ENABLE_ALL_REFLECTION(Primitive)
    Primitive(const std::string &name = "")
        : Utils::Transformf(), _name(name), coord_mode(Utils::WorldCoordinate), primitive_type(BASE_PRIMITIVE) {}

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

    Utils::Framef worldFrame() const { return Utils::Framef(_frame.origin(), Eigen::Matrix3f::Identity()); }
    Utils::Framef parentFrame() const {
        if (_parent) {
            return _parent->frame();
        }
        return worldFrame();
    }
    Utils::Framef localFrame() const { return _frame; }
    void translate(const Eigen::Vector3f &offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void rotate(const Eigen::Matrix3f &rotation);
    void scale(const Eigen::Vector3f &scale_factor);
    void generalTransform(const Eigen::Matrix4f &trans);
    virtual ~Primitive();

    // Utils::Transformf transform;
    // RayIntersectFunction ray_intersection;
    // RegionSelectFunction region_selection;
    virtual void rayIntersection(const Ray3f &ray, Intersection &intersection) {}
    virtual void regionSelection(ViewField &region, SurfaceRelation &relation,
                                 std::function<bool(SurfaceRelationType)> filter) {}
    // virtual void translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord, int mask)
    // {} virtual void rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask)
    // {} virtual void scaleWithRefCoord(const Eigen::Vector3f &scale_factor, const Utils::Transformf &ref_coord, int
    // mask) {} virtual void generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf
    // &ref_coord,
    //                                           int mask) {}

protected:
    std::string _name;
    BoundBox3f aabb;
    std::shared_ptr<Collider3f> _collider;
    Eigen::Vector3f _centroid;
    Utils::TransformCoordinate coord_mode;
    PrimitiveType primitive_type;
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
