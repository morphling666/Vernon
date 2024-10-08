#include "physics_engine/multibody.h"

namespace Vernon {
namespace Robotics {

class LQR {
public:
    LQR() {}
    void setMultibody(PhysicsEngine::MultiBody *multibody);
    void update(double delta_t);

protected:
    void getAB();
    std::unique_ptr<PhysicsEngine::MultiBodyAutoDiff> multibody_autodiff;
    PhysicsEngine::MultiBody *_multibody;
};

} // namespace Robotics
} // namespace Vernon