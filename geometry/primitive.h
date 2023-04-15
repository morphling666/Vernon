#ifndef PRIMITIVE_H
#define PRIMITIVE_H

// #include "utils/boundbox_new.h"
#include "utils/transform.h"
#include "utils/view_field.h"

namespace Vernon {

enum TransformCoordinate { WorldCoordinate, ParentCoordinate, LocalCoordinate };
struct Primitive {
    Primitive(Primitive *parent_ = nullptr) : coord_mode(LocalCoordinate), parent(parent_) {}
    template <typename IntersectionType> void rayIntersect(const Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<Intersection, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        rayIntersection(ray, intersection);
    }
    template <typename RelationType>
    void regionSelect(ViewField &region, RelationType &relation, std::function<bool(SurfaceRelationType)> filter) {
        static_assert(std::is_base_of_v<SurfaceRelation, RelationType>,
                      "IntersectionType should be derived from SurfaceRelation");
        regionSelection(region, relation, filter);
    }
    virtual ~Primitive() {}
    virtual void setParent(Primitive *parent_) {
        if (parent == parent_)
            return;
        if (parent_) {
            transform.setParent(&parent_->transform);
            parent_->addChild(this);
        } else if (parent) {
            parent->removeChild(this);
        }
        parent = parent_;
    }
    virtual void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr);
    inline void addChild(Primitive *p) { children[p->name] = p; }
    inline void removeChild(Primitive *p) { children.erase(p->name); }
    inline void setName(const std::string &name_) { name = name_; }
    inline void setCoordMode(TransformCoordinate mode) {
        coord_mode = mode;
        if (coord_mode == WorldCoordinate)
            transform.enableWorldProxy(&world_transform);
        else if (coord_mode == ParentCoordinate)
            transform.enableParentProxy(&parent_transform);
        else
            transform.disableProxy();
    }
    Transform *getCurrenTransform() {
        if (coord_mode == LocalCoordinate)
            return &transform;
        else if (coord_mode == WorldCoordinate)
            return &world_transform;
        else
            return &parent_transform;
    }
    inline Eigen::Vector3f &getCentriod() { return centroid; }
    inline BoundBox3f &getBoundBox() { return aabb; }
    virtual void primitiveTranslate(const Eigen::Vector3f &offset);
    virtual void primitiveScale(const Eigen::Vector3f &sc);
    virtual void primitiveRotate(float angle, const Eigen::Vector3f &axis);
    virtual void primitiveTransform(const Eigen::Matrix4f &trans);

    BoundBox3f aabb;
    VernonVector3 centroid;
    Transform transform;
    Transform world_transform;
    Transform parent_transform;
    TransformCoordinate coord_mode;
    std::string name;
    Primitive *parent;
    std::unordered_map<std::string, Primitive *> children;

protected:
    virtual void rayIntersection(const Ray3f &ray, Intersection &intersection) {}
    virtual void regionSelection(ViewField &region, SurfaceRelation &relation,
                                 std::function<bool(SurfaceRelationType)> filter) {}
};

CLASS_REFLECTION(Primitive)
FIELD_BEGIN(Primitive, "Primitive")
FIELD(name, Primitive, PROPERTY("Hint", "primitive name"), PROPERTY("Text", 100))
FIELD(transform, Primitive, PROPERTY("Hint", "coordinator transform"))
FIELD(coord_mode, Primitive,
      PROPERTY("Selection Option", reflection::ElemList(TO_STRING(WorldCoordinate), TO_STRING(ParentCoordinate),
                                                        TO_STRING(LocalCoordinate))),
      PROPERTY("Hint", "coordinator mode"))
FIELD_END
CLASS_REFLECTION_END

class PrimitiveGroup : public Primitive {
public:
    PrimitiveGroup(Primitive *parent_ = nullptr) : Primitive(parent_) {}
    inline Primitive *getPrimitive(const std::string &name_) { return children[name_]; }
    inline void packPrimitive(Primitive *p) {
        setParent(p->parent);
        p->setParent(this);
    }
    inline void unpackPrimitive(const std::string &name_) { children[name_]->setParent(parent); }
    inline void unpackGroup() {
        for (auto &child : children)
            unpackPrimitive(child.first);
    }
};

} // namespace Vernon

#endif
