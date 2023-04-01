#ifndef PRIMITIVE_H
#define PRIMITIVE_H

#include "utils/boundbox_new.h"
#include "utils/transform.h"

namespace Vernon {

enum TransformCoordinate { WorldCoordinate, ParentCoordinate, LocalCoordinate };
struct Primitive {
    Primitive(Primitive *parent_ = nullptr) : coord_mode(LocalCoordinate), parent(parent_) {}
    template <typename IntersectionType> void rayIntersect(const Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<Intersection, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        rayIntersection(ray, intersection);
    }
    // virtual void render() {}
    virtual ~Primitive() {}
    virtual void setParent(Primitive *parent_) {
        if (parent_) {
            transform.setParent(&parent->transform);
            parent_->addChild(this);
        } else if (parent) {
            parent->removeChild(this);
        }
        parent = parent_;
    }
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
};

class PrimitiveGroup : public Primitive {
public:
    PrimitiveGroup(Primitive *parent_ = nullptr) : Primitive(parent_) {}
    inline std::shared_ptr<Primitive> &getPrimitive(const std::string &name_) { return primitives[name_]; }
    inline void packPrimitive(std::shared_ptr<Primitive> &p) {
        setParent(p->parent);
        primitives[p->name] = p;
        p->setParent(this);
    }
    inline void unpackPrimitive(const std::string &name_) {
        primitives[name_]->setParent(parent);
        primitives.erase(name_);
    }

protected:
    std::unordered_map<std::string, std::shared_ptr<Primitive>> primitives;
};

} // namespace Vernon

#endif
