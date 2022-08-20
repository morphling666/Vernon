#ifndef MOTION_H
#define MOTION_H

//#include "basic_shape/object.h"
#include "cloth.h"
#include "elastic_body.h"
#include "fluid.h"
#include "rigid_body.h"

namespace Vernon {

class Motion {
public:
    Motion() {}
    void setFrame(float fps);
    void addObject(Object *obj);
    void collisionHanlde(PhysicalElement *pe1, PhysicalElement *pe2);
    void reset();
    void update();

private:
    std::unordered_set<Object *> obj_set;
    std::vector<PhysicalElement *> objects;
    float frame_interval;
};

}

#endif // MOTION_H
