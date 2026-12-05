#include "ground_patch.h"

#include "world/transform_hierarchy.h"

#include <algorithm>
#include <cmath>

namespace vernon {
namespace physics {

GroundPatch::GroundPatch(world::World &world, GroundSampler sampler, GroundPatchOptions options)
    : world_(&world), sampler_(std::move(sampler)), options_(std::move(options)), entity_(world.create()),
      heights_(Eigen::MatrixXf::Zero(2, 2), Eigen::Vector2f::Ones()) {}

Result<std::unique_ptr<GroundPatch>, std::string> GroundPatch::spawn(world::World &world, GroundSampler sampler,
                                                                     const Eigen::Vector2d &center,
                                                                     GroundPatchOptions options) {
    if (!(options.cell > 0.0) || !(options.size >= options.cell) || !(options.recenter > 0.0)) {
        return Err(std::string("a ground patch has positive cells no larger than itself and recenters"));
    }
    std::unique_ptr<GroundPatch> patch(new GroundPatch(world, std::move(sampler), std::move(options)));
    if (auto sampled = patch->sample(center); !sampled) {
        return Err(std::move(sampled).unwrap_err());
    }
    return Ok(std::move(patch));
}

GroundPatch::~GroundPatch() {
    if (world_->alive(entity_)) {
        world_->destroy(entity_).expect("a live entity is destroyed");
    }
}

Result<Unit, std::string> GroundPatch::follow(const Eigen::Vector2d &point) {
    if ((point - center_).norm() < options_.recenter) {
        return Ok(unit);
    }
    return sample(point);
}

f64 GroundPatch::height(const Eigen::Vector2d &point) const {
    const Eigen::Vector2f half = heights_.size() / 2.0F;
    const Eigen::Vector2f local = (point - center_).cast<f32>().cwiseMax(-half).cwiseMin(half);
    return base_ + heights_.sampleHeight(local.x(), local.y()).value_or(0.0F);
}

Result<Unit, std::string> GroundPatch::sample(const Eigen::Vector2d &center) {
    const int count = static_cast<int>(std::ceil(options_.size / options_.cell)) + 1;
    const f64 half = 0.5 * options_.cell * (count - 1);
    auto base = sampler_(center);
    if (!base) {
        return Err("cannot sample the ground under a patch: " + std::move(base).unwrap_err());
    }
    // Rows go along y and columns along x, from the patch's low corner.
    Eigen::MatrixXf heights(count, count);
    for (int row = 0; row < count; ++row) {
        for (int col = 0; col < count; ++col) {
            const Eigen::Vector2d point =
                center + Eigen::Vector2d(col * options_.cell - half, row * options_.cell - half);
            auto height = sampler_(point);
            if (!height) {
                return Err("cannot sample the ground under a patch: " + std::move(height).unwrap_err());
            }
            heights(row, col) = static_cast<f32>(height.unwrap() - base.unwrap());
        }
    }
    heights_ = geometry::Heightmapf(std::move(heights), Eigen::Vector2f::Constant(static_cast<f32>(options_.cell)));
    center_ = center;
    base_ = base.unwrap();
    const auto pose =
        utils::RigidTransform<f64, 3>::from(utils::Rotation<f64, 3>{}, Eigen::Vector3d(center.x(), center.y(), base_));
    if (!pose) {
        return Err(std::string("a ground patch's center is finite"));
    }
    if (auto placed = world_->set(entity_, ParentFromLocal{world::Entity{}, pose.unwrap()}); !placed) {
        return placed;
    }
    return world_->set(entity_, Collider{heights_, options_.material});
}

} // namespace physics
} // namespace vernon
