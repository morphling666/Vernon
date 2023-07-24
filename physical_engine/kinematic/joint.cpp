#include "joint.h"

namespace Vernon {
namespace Kinematic {

#define PARALLEL 0
#define INTERSECT 1
#define NON_PLANNAR 2

class StraightLine {
public:
    StraightLine(const VernonVector3 &pos, const VernonVector3 &dir) : position(pos), direction(dir.normalized()) {}
    VernonVector3 position;
    VernonVector3 direction;
};

int commonPerpendicular(const StraightLine &line1, const StraightLine &line2, VernonVector3 &start,
                        VernonVector3 &end) {
    return 0;
}

void FixedJoint::render() {}

VernonLink::VernonLink(const std::string &name) {}

void VernonLink::render() {}

Skeleton::Skeleton() {}

void Skeleton::buildSkeleton() {}

void Skeleton::updateJointCoordinate(FixedJoint *parent_joint, FixedJoint *child_joint) {}

} // namespace Kinematic
} // namespace Vernon
