#ifndef VERNON_PHYSICS_ARTICULATION_H
#define VERNON_PHYSICS_ARTICULATION_H

#include "kinematics/skeleton.h"
#include "world/world.h"

#include <memory>
#include <string>
#include <vector>

namespace vernon {
namespace physics {

/// Makes its entity a joint of an articulation, named by its `world::Name`. The joint sits in the link before it, or in
/// the articulation's root for a joint out of the base; its rigid `ParentFromLocal` is its frame there at rest. The one
/// link after it is its spatial child, whose frame is the joint's frame moved by the joint's motion.
struct Joint {
    kinematics::JointParam param;
};

/// Makes its entity the root of an articulated body, whose links are entities below it moved by their joints. The root
/// is the model's massless base, placed in world space by a rigid transform with +z up: a model's gravity acts along
/// its base's -z. `q`, `v` and `tau` are laid out as in the model's kinematic graph; `tau` acts for one step.
struct Articulation {
    std::shared_ptr<const kinematics::Skeleton> model;
    /// Bone i's link; bone 0's is the root.
    std::vector<world::Entity> links;
    /// The joint entity moving bone i's link; null for bone 0 and for a link hanging from the root by the floating
    /// joint the model gives it.
    std::vector<world::Entity> joints;
    Eigen::VectorXd q;
    Eigen::VectorXd v;
    Eigen::VectorXd tau;
};

/// Makes `root` the root of an articulation of `links`, at rest. Each link has a `world::Name`, unique among the links,
/// and a `BodyInertia`. A link's spatial parent is either a `Joint` entity, itself below `root` or another link, or
/// `root`, from which the link hangs by a floating joint. Joint names are unique and each joint moves one link. The
/// joints' rest poses are read here; moving a joint entity later does not change the model.
Result<Unit, std::string> articulate(world::World &world, world::Entity root, const std::vector<world::Entity> &links);

/// Places each link of the articulation at `root` in its joint, or in the root, under the articulation's configuration.
Result<Unit, std::string> poseLinks(world::World &world, world::Entity root);

} // namespace physics
} // namespace vernon

#endif
