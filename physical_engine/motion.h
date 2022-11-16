#ifndef MOTION_H
#define MOTION_H

//#include "basic_shape/object.h"
#include "cloth.h"
#include "elastic_body.h"
#include "fluid.h"
#include "rigid_body.h"
#include "geometry/mesh/polygon_mesh.h"

namespace Vernon {

class Motion {
public:
    Motion() {}
    void setFrame(float fps);
    void addObject(std::shared_ptr<Object> &obj);
    void collisionHanlde(std::shared_ptr<PhysicalElement> &pe1, std::shared_ptr<PhysicalElement> &pe2);
    void reset();
    void update();

private:
    std::unordered_set<Object *> obj_set;
    std::vector<std::shared_ptr<PhysicalElement>> objects;
    float frame_interval;
};

}

#endif // MOTION_H
