#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

#include "utils/sphere_boundbox.h"

enum PhysicalTraits { NONE_TRAIT, RIGID_BODY, CLOTH, ELASTIC_BODY, FLUID };

enum BoundBoxType { AXIS_ALIGNED_BOX, SPHERE_BOX };

class PhysicalElement {
public:
    virtual void resetStatus() = 0;
    virtual void preprocessStatus(float delta_t) = 0;
    virtual void collisionHandle(PhysicalElement *pe, float delta_t) = 0;
    virtual void postprocessStatus() = 0;
    virtual void initStatus() = 0;
    virtual ~PhysicalElement() {}
    PhysicalTraits trait;
    BoundBoxType box_type;
    SphereBoundBox sbb;
    BoundBox aabb;
};

#endif
