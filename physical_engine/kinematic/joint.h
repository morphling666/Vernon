#ifndef JOINT_H
#define JOINT_H

#include "geometry/mesh/polygon_mesh.h"

namespace Vernon {
namespace Kinematic {

enum JointType { REVOLUTE_JOINT, CONTINUIOUS_JOINT, PRISMATRIC_JOINT, FIXED_JOINT, FLOATING_JOINT, PLANAR_JOINT };

class VernonLink;

class FixedJoint {
public:
    FixedJoint(const std::string &name) : _name(name), _type(FIXED_JOINT), DOF(0) {}
    void render();
    std::string name() const { return _name; }
    JointType type() const { return _type; }

protected:
    std::string _name;
    JointType _type;
    VernonLink *parent_link;
    VernonLink *child_link;
    Transform transform;
    // degrees of freedom
    int DOF;
};

class FloatingJoint : public FixedJoint {
public:
    FloatingJoint(const std::string &name) : FixedJoint(name) {
        _type = FLOATING_JOINT;
        DOF = 6;
    }
};

class PrismaticJoint : public FixedJoint {
public:
    PrismaticJoint(const std::string &name, const VernonVector3 &dir, const VernonVector3 &pos = VernonVector3::Zero())
        : FixedJoint(name), direction(dir), origin(pos) {
        _type = PRISMATRIC_JOINT;
        DOF = 1;
    }

protected:
    VernonVector3 direction;
    VernonVector3 origin;
};

class RevolauteJoint : public FixedJoint {
public:
    RevolauteJoint(const std::string &name, const VernonVector3 &axis_,
                   const VernonVector3 &pos = VernonVector3::Zero())
        : FixedJoint(name), axis(axis_), origin(pos) {
        _type = REVOLUTE_JOINT;
        DOF = 1;
    }

protected:
    VernonVector3 axis;
    VernonVector3 origin;

private:
    double lower_limit;
    double upper_limit;
};

class ContinousJoint : public RevolauteJoint {
public:
    ContinousJoint(const std::string &name, const VernonVector3 &axis_,
                   const VernonVector3 &pos = VernonVector3::Zero())
        : RevolauteJoint(name, axis_, pos) {
        _type = CONTINUIOUS_JOINT;
    }
};

class PlanarJoint : public FixedJoint {
public:
    PlanarJoint(const std::string &name, const VernonVector3 &normal_, const VernonVector3 &pos = VernonVector3::Zero())
        : FixedJoint(name), normal(normal_), origin(pos) {
        _type = PLANAR_JOINT;
        DOF = 2;
    }

protected:
    VernonVector3 normal;
    VernonVector3 origin;
};

class VernonLink {
public:
    VernonLink(const std::string &name);
    void render();

protected:
    std::string name;
    double mass;
    Eigen::Matrix3d inertia;
    std::vector<PolygonMesh *> geometry;
};

class Actuator {
public:
    Actuator(const std::string &name) {}

protected:
    std::string name;
};

class Skeleton {
public:
    Skeleton();
    Skeleton(const std::string &path);
    void buildSkeleton();
    void updateJointCoordinate(FixedJoint *parent_joint, FixedJoint *child_joint);

protected:
    FixedJoint *root;
    // DH parameter (alpha_{i-1}, a_{i-1}, d_i, theta_i)
    Eigen::VectorXd link_twist;
    Eigen::VectorXd link_length;
    Eigen::VectorXd link_offset;
    Eigen::VectorXd joint_angle;
};

} // namespace Kinematic

} // namespace Vernon

#endif
