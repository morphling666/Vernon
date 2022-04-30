#ifndef MOTION_H
#define MOTION_H

//#include "basic_shape/object.h"
#include "cloth.h"
#include "elastic_body.h"
#include "fluid.h"
#include "rigid_body.h"

class Motion {
public:
    Motion() { is_init = false; }
    void setFrame(float fps);
    void addRigidObject(Object *obj);
    void addCloth(Object *obj);
    void addObject(Object *obj);
    void collisionHanlde(PhysicalElement *pe1, PhysicalElement *pe2);
    bool isInit() { return is_init; }
    void initDone() { is_init = true; }
    void reset();
    void update();

private:
    std::vector<RigidBody> rigid_objects;
    std::vector<Cloth> cloth_objects;
    std::vector<PhysicalElement *> objects;
    float frame_interval;
    bool is_init;
};

#endif // MOTION_H
