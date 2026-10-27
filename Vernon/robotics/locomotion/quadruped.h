#ifndef VERNON_ROBOTICS_LOCOMOTION_QUADRUPED_H
#define VERNON_ROBOTICS_LOCOMOTION_QUADRUPED_H

#include "asset/asset_handle.h"
#include "locomotion.h"
#include "robotics/robot.h"

#include <memory>
#include <string>

namespace vernon {
namespace robotics {

/// A leg's joints, from the body down, and the frame at the center of its spherical foot, by their names.
struct QuadrupedLeg {
    std::string hip_roll;
    std::string hip_pitch;
    std::string knee;
    std::string foot;
};

/// A quadruped robot: its prefab, the link the legs hang from, its legs, the joint angles it stands with, its feet's
/// radius, and its locomotion's options. The options' mass, inertia, footholds and body height are measured from
/// the robot standing when it spawns.
struct QuadrupedModel {
    asset::AssetId prefab;
    std::string body;
    LegArray<QuadrupedLeg> legs;
    LegArray<Eigen::Vector3d> stance;
    f64 foot_radius{0.0};
    LocomotionOptions options;
};

/// Boston Dynamics' LittleDog (`robots/littledog`), with MIT's gains scaled to its mass.
QuadrupedModel littleDog();

/// A quadruped walking by `QuadrupedLocomotion` as its root's `LocomotionCommand` asks, the ground under it given by
/// a `GroundHeight`. Its controller commands the torque actuators of the legs' joints.
class Quadruped : public Robot {
public:
    /// Spawns `model` simulated in `world` with its feet on the ground under `position`, heading `yaw` (radians
    /// counterclockwise from +x), commanded to stand.
    static Result<std::unique_ptr<Quadruped>, std::string> spawn(world::World &world, const QuadrupedModel &model,
                                                                 const Eigen::Vector2d &position, f64 yaw,
                                                                 GroundHeight ground);

    void update(const std::vector<physics::ColliderContact> &contacts, f64 time_step) override;

    /// The robot as its controller sees it now.
    QuadrupedState state() const;
    const QuadrupedLocomotion &locomotion() const { return *locomotion_; }

private:
    struct Joint {
        world::Entity entity;
        Eigen::Vector3d axis;
        int velocity{0};
    };
    struct Leg {
        std::array<Joint, 3> joints;
        world::Entity foot;
    };

    Quadruped(world::World &world, world::Entity root);

    int body_bone_{0};
    LegArray<Leg> legs_;
    std::unique_ptr<QuadrupedLocomotion> locomotion_;
    std::string reported_error_;
};

} // namespace robotics
} // namespace vernon

#endif
