#ifndef PRIMITIVE_H
#define PRIMITIVE_H

// #include "utils/boundbox_new.h"
#include "utils/transform.h"
#include "utils/view_field.h"

namespace Vernon {

struct Primitive {
    Primitive(Utils::TransformTreeSystem<Primitive> *sys = nullptr) : coord_mode(Utils::WorldCoordinate), system(sys) {}
    Primitive(const std::string &name, Utils::TransformTreeSystem<Primitive> *sys = nullptr)
        : _name(name), coord_mode(Utils::WorldCoordinate), system(sys) {}
    void setTransformTreeSystem(Utils::TransformTreeSystem<Primitive> *sys) { system = sys; }
    Utils::TransformTreeSystem<Primitive> *transformTreeSystem() { return system; }
    template <typename IntersectionType> void rayIntersect(const Utils::Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<Utils::Intersection, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        rayIntersection(ray, intersection);
    }
    template <typename RelationType>
    void regionSelect(ViewField &region, RelationType &relation, std::function<bool(SurfaceRelationType)> filter) {
        static_assert(std::is_base_of_v<SurfaceRelation, RelationType>,
                      "IntersectionType should be derived from SurfaceRelation");
        regionSelection(region, relation, filter);
    }
    void setName(const std::string &name) {
        if (system) {
            system->updateNodeName(_name, name);
        }
        _name = name;
    }
    std::string name() const { return _name; }
    inline void setCoordMode(Utils::TransformCoordinate mode) { coord_mode = mode; }
    Utils::Transform getWorldTransform() const { return Utils::Transform(centroid); }
    Utils::Transform getLocalTransform() const { return transform; }
    inline Eigen::Vector3f &getCentriod() { return centroid; }
    inline Utils::BoundBox3f &getBoundBox() { return aabb; }
    void translate(const Eigen::Vector3f &offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void rotate(const Eigen::Matrix3f &rotation);
    void scale(const Eigen::Vector3f &scale_factor);
    void generalTransform(const Eigen::Matrix4f &trans);
    virtual void translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transform &ref_coord) {}
    virtual void rotateWithRefCoord(float angle, const Eigen::Vector3f &axis, const Utils::Transform &ref_coord) {
        rotateWithRefCoord(Eigen::AngleAxisf(angle, axis.normalized()).toRotationMatrix(), ref_coord);
    }
    virtual void rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transform &ref_coord) {}
    virtual void scaleWithRefCoord(const Eigen::Vector3f &scale_factor, const Utils::Transform &ref_coord) {}
    virtual void generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transform &ref_coord) {}
    virtual ~Primitive();
    std::string _name;
    Utils::TransformCoordinate coord_mode;
    Utils::BoundBox3f aabb;
    Eigen::Vector3f centroid;
    Utils::Transform transform;

protected:
    Utils::TransformTreeSystem<Primitive> *system;
    virtual void rayIntersection(const Utils::Ray3f &ray, Utils::Intersection &intersection) {}
    virtual void regionSelection(ViewField &region, SurfaceRelation &relation,
                                 std::function<bool(SurfaceRelationType)> filter) {}
};

CLASS_REFLECTION(Primitive)
FIELD_BEGIN(Primitive)
FIELD(_name, Primitive, PROPERTY("Hint", "primitive name"), PROPERTY("Text", 100))
FIELD(transform, Primitive, PROPERTY("Hint", "coordinator transform"))
FIELD(coord_mode, Primitive,
      PROPERTY("Selection Option",
               reflection::ElemList(STR(WorldCoordinate), STR(ParentCoordinate), STR(LocalCoordinate))),
      PROPERTY("Hint", "coordinator mode"))
FIELD_END
CLASS_REFLECTION_END

class PrimitiveGroup : public Primitive {
public:
    PrimitiveGroup(Utils::TransformTreeSystem<Primitive> *sys = nullptr) : Primitive(sys) {}
    PrimitiveGroup(const std::string &name, Utils::TransformTreeSystem<Primitive> *sys = nullptr)
        : Primitive(name, sys) {}
    inline Primitive *getPrimitive(const std::string &name_) { return _children[name_]; }
    inline void packIntoGroup(Primitive *p) {
        centroid.setZero();
        aabb.minVertex.setZero();
        aabb.maxVertex.setZero();
        _children[p->name()] = p;
        for (auto &child : _children) {
            centroid += child.second->centroid;
            aabb.Union(child.second->aabb);
        }
        centroid /= _children.size();
        transform.origin = centroid;
    }
    inline void unpackFromGroup(const std::string &name_) {
        centroid.setZero();
        aabb.minVertex.setZero();
        aabb.maxVertex.setZero();
        _children.erase(name_);
        for (auto &child : _children) {
            centroid += child.second->centroid;
            aabb.Union(child.second->aabb);
        }
        centroid /= _children.size();
        transform.origin = centroid;
    }
    inline void unpackGroup() {
        for (auto &child : _children)
            unpackFromGroup(child.first);
    }
    std::unordered_map<std::string, Primitive *> &children() { return _children; }

protected:
    std::unordered_map<std::string, Primitive *> _children;
};

} // namespace Vernon

#endif
