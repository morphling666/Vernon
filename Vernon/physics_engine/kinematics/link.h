#ifndef LINK_H
#define LINK_H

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

    int link_id;
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif