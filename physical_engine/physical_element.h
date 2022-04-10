#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

enum PhysicalTriats { RIGID_BODY, CLOTH, FLUID };

class PhysicalElement {
public:
    virtual void resetStatus() = 0;
    virtual void updateStatus(float delt_t) = 0;
    PhysicalTriats trait;
};

#endif
