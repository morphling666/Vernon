#ifndef PRIMITIVE_H
#define PRIMITIVE_H

#include "common/view_field.h"
#include "utils/transform.h"

namespace Vernon {

class Scene;
namespace Geometry {

enum PrimitiveType { BASE_PRIMITIVE = 0, POINT, EDGE, FACE, CURVE, SURFACE, POLYGON_MESH, PRIMITIVE_GROUP };

class Primitive {
public:
    ENABLE_ALL_REFLECTION(Primitive)
    Primitive() : Primitive("") {}
    Primitive(const std::string &name)
        : _name(name), coord_mode(Utils::WorldCoordinate), primitive_type(BASE_PRIMITIVE) {}
    void initFunction() {
        transform.translate_with_refcoord = [this](const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord,
                                                   int mask) { translateWithRefCoord(offset, ref_coord, mask); };
        transform.rotate_with_refcoord = [this](const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord,
                                                int mask) { rotateWithRefCoord(rotation, ref_coord, mask); };
        transform.scale_with_refcoord = [this](const Eigen::Vector3f &scale_factor, const Utils::Transformf &ref_coord,
                                               int mask) { scaleWithRefCoord(scale_factor, ref_coord, mask); };
        ray_intersection = [this](const Ray3f &ray, Intersection &intersection) { rayIntersection(ray, intersection); };
        region_selection = [this](ViewField &region, SurfaceRelation &relation,
                                  std::function<bool(SurfaceRelationType)> filter) {
            regionSelection(region, relation, filter);
        };
    }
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

    Utils::Transformf worldTransform() { return Utils::Transformf(transform.origin(), Eigen::Matrix3f::Identity()); }
    Utils::Transformf parentTransform() {
        Utils::TransformTree<float> *tree = transform.tree();
        if (tree) {
            int node_id = tree->nodeId(&transform);
            int pnode = tree->parent(node_id);
            if (pnode != -1) {
                return *(tree->node(pnode));
            }
        }
        return worldTransform();
    }
    Utils::Transformf localTransform() { return transform; }
    void translate(const Eigen::Vector3f &offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void rotate(const Eigen::Matrix3f &rotation);
    void scale(const Eigen::Vector3f &scale_factor);
    void generalTransform(const Eigen::Matrix4f &trans);
    virtual ~Primitive();

    Utils::Transformf transform;
    RayIntersectFunction ray_intersection;
    RegionSelectFunction region_selection;
    virtual void rayIntersection(const Ray3f &ray, Intersection &intersection) {}
    virtual void regionSelection(ViewField &region, SurfaceRelation &relation,
                                 std::function<bool(SurfaceRelationType)> filter) {}
    virtual void translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord, int mask) {}
    virtual void rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask) {}
    virtual void scaleWithRefCoord(const Eigen::Vector3f &scale_factor, const Utils::Transformf &ref_coord, int mask) {}
    virtual void generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf &ref_coord,
                                              int mask) {}

protected:
    std::string _name;
    BoundBox3f aabb;
    std::shared_ptr<Collider3f> _collider;
    Eigen::Vector3f _centroid;
    Utils::TransformCoordinate coord_mode;
    PrimitiveType primitive_type;
};

class PrimitiveGroup : public Primitive {
public:
    PrimitiveGroup() : Primitive() { primitive_type = PRIMITIVE_GROUP; }
    PrimitiveGroup(const std::string &name) : Primitive(name) { primitive_type = PRIMITIVE_GROUP; }
    void packIntoGroup(const std::shared_ptr<Primitive> &p) {
        _centroid.setZero();
        aabb.minVertex().setZero();
        aabb.maxVertex().setZero();
        _children[p->name()] = p;
        for (auto &child : _children) {
            _centroid += child.second->centroid();
            aabb.Union(child.second->axisAlignBoundBox());
        }
        _centroid /= _children.size();
        transform.origin() = _centroid;
    }
    void unpackFromGroup(const std::string &name_) {
        _centroid.setZero();
        aabb.minVertex().setZero();
        aabb.maxVertex().setZero();
        _children.erase(name_);
        for (auto &child : _children) {
            _centroid += child.second->centroid();
            aabb.Union(child.second->axisAlignBoundBox());
        }
        _centroid /= _children.size();
        transform.origin() = _centroid;
    }
    void unpackGroup() {
        for (auto &child : _children)
            unpackFromGroup(child.first);
    }
    bool isEmpty() { return !_children.size(); }
    std::shared_ptr<Primitive> child(const std::string &name_) { return _children[name_]; }
    std::unordered_map<std::string, std::shared_ptr<Primitive>> &children() { return _children; }

protected:
    void rayIntersection(const Ray3f &ray, Intersection &intersection) override;
    void regionSelection(ViewField &region, SurfaceRelation &relation,
                         std::function<bool(SurfaceRelationType)> filter) override;
    void translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord, int mask) override;
    void rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask) override;
    void scaleWithRefCoord(const Eigen::Vector3f &scale_factor, const Utils::Transformf &ref_coord, int mask) override;
    void generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf &ref_coord,
                                      int mask) override;
    std::unordered_map<std::string, std::shared_ptr<Primitive>> _children;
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
FIELD(transform, Geometry::Primitive, PROPERTY("Hint", "coordinator transform"))
FIELD(coord_mode, Geometry::Primitive,
      PROPERTY("Selection Option",
               reflection::ElemList(STR(WorldCoordinate), STR(ParentCoordinate), STR(LocalCoordinate))),
      PROPERTY("Hint", "coordinator mode"))
FIELD_END
CLASS_REFLECTION_END

} // namespace Vernon

#endif
