#include "fluid.h"
#include "geometry/mesh/polygon_mesh.h"
#include "liquid.h"
#include "multibody.h"
#include "rigid_body.h"
#include "utils/spatial_hashing.h"

namespace Vernon {

namespace PhysicsEngine {

struct CollisionEvent {
    std::pair<Kinematics::VernonLink *, Kinematics::VernonLink *> collision_pair;
};

class PhysicsSimulator {
public:
    PhysicsSimulator(float time_step = 20.0) : _time_step(time_step) {}
    void setScene(Scene *sc);
    void addMultibody(MultiBody *multibody);
    void advance(float total_time = -1);
    void update();
    void handleCollision();

protected:
    std::queue<CollisionEvent> collision_events;
    SpatialHashing<float, Kinematics::VernonLink, 3> sph;
    std::vector<MultiBody *> multibodys;
    Scene *scene;
    float _time_step;
};

} // namespace PhysicsEngine
} // namespace Vernon