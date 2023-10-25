#include "fluid.h"
#include "geometry/mesh/polygon_mesh.h"
#include "liquid.h"
#include "multibody.h"
#include "rigid_body.h"

namespace Vernon {
namespace PhysicsEngine {

class PhysicsSimulator {
public:
    PhysicsSimulator(float time_step = 20.0) : _time_step(time_step) {}
    void setScene(Scene *sc);
    void advance(float total_time = -1);
    void update();

protected:
    MultiBody *multibody;
    Scene *scene;
    float _time_step;
};

} // namespace PhysicsEngine
} // namespace Vernon