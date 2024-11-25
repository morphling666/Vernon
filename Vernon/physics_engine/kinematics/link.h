#ifndef LINK_H
#define LINK_H

#include "geometry/mesh/polygon_mesh.h"
#include "scene/object.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

class Link : public Object {
public:
    Link(std::string name);
    float &mass();
    const float &mass() const;
    Eigen::Matrix3f &inertia();
    const Eigen::Matrix3f &inertia() const;

    RigidBody &rigidBody();
    const RigidBody &rigidBody() const;
    int link_id;
};

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon

#endif