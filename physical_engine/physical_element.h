#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

enum PhysicalTraits { NONE_TRAIT, RIGID_BODY, CLOTH, FLUID };

class PhysicalElement {
public:
    virtual void resetStatus() = 0;
    virtual void preprocessStatus(float delt_t) = 0;
    virtual void collisionHandle(PhysicalElement *pe, float delta_t) = 0;
    virtual void postprocessStatus() = 0;
    virtual void initStatus() = 0;
    virtual ~PhysicalElement() {}
    PhysicalTraits trait;
};

#endif
