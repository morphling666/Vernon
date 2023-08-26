#ifndef MOTION_H
#define MOTION_H

#include "cloth.h"
#include "elastic_body.h"
#include "fluid.h"
#include "geometry/mesh/polygon_mesh.h"
#include "liquid.h"
#include "rigid_body.h"

namespace Vernon {
namespace PhysicsEngine {

class Motion {
public:
    Motion() {}
    void setFrame(float fps);
    void addObject(std::shared_ptr<Geometry::Object> &obj);
    void collisionHanlde(std::shared_ptr<PhysicalElement> &pe1, std::shared_ptr<PhysicalElement> &pe2);
    void reset();
    void update();

private:
    std::vector<std::shared_ptr<PhysicalElement>> objects;
    float frame_interval;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif // MOTION_H
