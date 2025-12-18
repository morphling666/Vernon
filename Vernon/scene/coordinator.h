#ifndef VERNON_COORDINATOR_H
#define VERNON_COORDINATOR_H

#include "scene/component/mesh_component.h"
#include "scene/object.h"
namespace vernon {

enum class CoordinateActiveComponent { ComponentNone, ComponentX, ComponentY, ComponentZ, ComponentCenter };

enum class CoordinateMode { MoveMode, ScaleMode, RotateMode };

class Coordinator : public Object {
public:
    Coordinator();

private:
    NonDeformableMeshComponent *cube_center_;
    // scale_coord object
    NonDeformableMeshComponent *cube_x_;
    NonDeformableMeshComponent *cube_y_;
    NonDeformableMeshComponent *cube_z_;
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

    CoordinateMode mode_{CoordinateMode::MoveMode};
    CoordinateActiveComponent active_comp_{CoordinateActiveComponent::ComponentNone};

    bool fixed_{false};
};

} // namespace vernon

#endif