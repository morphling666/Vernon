#include "joint.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

Joint::Joint(const std::string &name, JointType type, int dof) : Geometry::Object(name), jtype(type), DOF(dof) {}

void Joint::setChildParentLink(const std::string &child_name, const std::string &parent_name) {
    child_link_name = child_name;
    parent_link_name = parent_name;
}

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon
