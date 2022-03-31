#ifndef MOTION_H
#define MOTION_H

#include "basic_shape/object.h"
#include "rigid_body.h"

class Motion {
public:
    Motion() {}
    void setFrame(float delat_t);
    void addRigidObject(Object *obj);
    void update();

private:
    std::vector<RigidBody> rigid_objects;
    float frame_interval;
};

#endif // MOTION_H
