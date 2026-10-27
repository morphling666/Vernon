#ifndef VERNON_PHYSICS_ENGINE_GROUND_PATCH_H
#define VERNON_PHYSICS_ENGINE_GROUND_PATCH_H

#include "physics_engine/physics_components.h"
#include "world/world.h"

#include <Eigen/Core>

#include <functional>
#include <memory>
#include <string>

namespace vernon {
namespace physics {

/// The height of a ground under world point (x, y).
using GroundSampler = std::function<Result<f64, std::string>(const Eigen::Vector2d &)>;

struct GroundPatchOptions {
    /// The side of the square patch, in meters.
    f64 size{4.0};
    /// The side of its cells.
    f64 cell{0.1};
    /// How far the followed point may get from the patch's center before the patch moves under it again.
    f64 recenter{1.0};
    ContactMaterial material;
};

/// A static heightmap collider over a square of a ground around a point, sampled again around the point it follows
/// when the point nears the square's edge: the part of a ground too large to collide with whole, such as a planet's
/// terrain, that a robot walks on. Its entity holds the collider, placed at the square's center on the ground, the
/// heights relative to there so they stay precise far from the world's origin.
class GroundPatch {
public:
    /// A patch around `center` in `world`, which must outlive it.
    static Result<std::unique_ptr<GroundPatch>, std::string>
    spawn(world::World &world, GroundSampler sampler, const Eigen::Vector2d &center, GroundPatchOptions options = {});
    GroundPatch(const GroundPatch &) = delete;
    GroundPatch &operator=(const GroundPatch &) = delete;
    /// Destroys the patch's entity, unless something else already did.
    ~GroundPatch();

    /// Samples the ground around `point` again when `point` is `recenter` or farther from the center; the patch stays
    /// where it was when sampling fails.
    Result<Unit, std::string> follow(const Eigen::Vector2d &point);
    /// The patch's height under world point (x, y), the point moved onto the patch's edge when it is off the patch.
    f64 height(const Eigen::Vector2d &point) const;

    world::Entity entity() const { return entity_; }
    const Eigen::Vector2d &center() const { return center_; }

private:
    GroundPatch(world::World &world, GroundSampler sampler, GroundPatchOptions options);
    Result<Unit, std::string> sample(const Eigen::Vector2d &center);

    world::World *world_;
    GroundSampler sampler_;
    GroundPatchOptions options_;
    world::Entity entity_;
    Eigen::Vector2d center_{Eigen::Vector2d::Zero()};
    f64 base_{0.0};
    geometry::Heightmapf heights_;
};

} // namespace physics
} // namespace vernon

#endif
