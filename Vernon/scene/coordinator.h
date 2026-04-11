#ifndef VERNON_COORDINATOR_H
#define VERNON_COORDINATOR_H

#include "scene/component/mesh_component.h"
#include "scene/object.h"
#include <unordered_set>

namespace vernon {

enum class CoordinateActiveComponent {
    ComponentNone,
    ComponentX,
    ComponentY,
    ComponentZ,
    ComponentCenter,
    ComponentXY,
    ComponentXZ,
    ComponentYZ
};

// none mode will hide all
enum class CoordinateMode { NoneMode, MoveMode, ScaleMode, RotateMode };

class Coordinator : public Object {
public:
    Coordinator();

    CoordinateMode getMode() const;
    void setMode(CoordinateMode mode);

    void alignFrame(const utils::Frame3f &frame);

    const std::unordered_set<const NonDeformableMeshComponent *> &activedComponents() const;

    const std::unordered_set<const NonDeformableMeshComponent *> &visibleComponents() const;

    void rayIntersection(const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) const;

    CoordinateActiveComponent activate(const Primitive3f *comp);

private:
    NonDeformableMeshComponent *sphere_center_;
    // scale_coord object
    NonDeformableMeshComponent *cylinder_x_;
    NonDeformableMeshComponent *cylinder_y_;
    NonDeformableMeshComponent *cylinder_z_;
    NonDeformableMeshComponent *scale_x_;
    NonDeformableMeshComponent *scale_y_;
    NonDeformableMeshComponent *scale_z_;
    // move_coord object
    NonDeformableMeshComponent *move_x_;
    NonDeformableMeshComponent *move_y_;
    NonDeformableMeshComponent *move_z_;
    // rotate_coord object
    NonDeformableMeshComponent *rotate_x_;
    NonDeformableMeshComponent *rotate_y_;
    NonDeformableMeshComponent *rotate_z_;

    // plane object
    NonDeformableMeshComponent *plane_xy_;
    NonDeformableMeshComponent *plane_xz_;
    NonDeformableMeshComponent *plane_yz_;

    std::unordered_set<const NonDeformableMeshComponent *> visible_comps_;
    // use case when mouse hover or hit
    std::unordered_set<const NonDeformableMeshComponent *> actived_comps_;

    CoordinateMode mode_{CoordinateMode::MoveMode};
    CoordinateActiveComponent active_comp_{CoordinateActiveComponent::ComponentNone};

    bool fixed_{false};
};

} // namespace vernon

#endif