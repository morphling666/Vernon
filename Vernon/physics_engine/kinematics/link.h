#ifndef LINK_H
#define LINK_H

#include "geometry/mesh/polygon_mesh.h"
#include "scene/object.h"

namespace vernon {
namespace physics {
namespace kinematics {

class Link : public Object {
public:
    Link(std::string name);

    double mass() const;
    Eigen::Matrix3d inertia() const;

    void setMass(double mass);
    void setInertia(Eigen::Matrix3d inertia);
    // const float &mass() const;
    // Eigen::Matrix3f &inertia();
    // const Eigen::Matrix3f &inertia() const;

    // RigidBody &rigidBody();
    // const RigidBody &rigidBody() const;
    int link_id;
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif