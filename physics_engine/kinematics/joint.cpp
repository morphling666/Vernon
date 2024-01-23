#include "joint.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

void Joint::setChildParentLink(const std::string &child_name, const std::string &parent_name) {
    child_link_name = child_name;
    parent_link_name = parent_name;
}

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon
