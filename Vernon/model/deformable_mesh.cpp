#include "model/deformable_mesh.h"

#include "model/mesh_build.h"

#include <algorithm>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

/// The state's particles in its entity's frame.
template <typename Access>
Result<std::shared_ptr<const render::DeformedPose>, std::string> localPose(const Access &world, world::Entity entity,
                                                                           const physics::DeformableState &state) {
    Rigid local_from_world;
    if (const auto placed = world.template get<WorldFromLocal>(entity)) {
        const auto rigid = transformAs<Rigid>(placed->get().transform);
        if (!rigid) {
            return Err("deformable " + world::describe(entity) + " is not placed by a rigid transform");
        }
        local_from_world = rigid->get().inverse();
    }
    std::vector<Eigen::Vector3f> particles(state.positions.size());
    std::transform(state.positions.begin(), state.positions.end(), particles.begin(),
                   [&](const Eigen::Vector3d &point) { return local_from_world.mapPoint(point).cast<f32>(); });
    return Ok(std::make_shared<const render::DeformedPose>(std::move(particles)));
}

} // namespace

Result<Mesh, std::string> drawDeformable(world::World &world, world::Entity entity, world::Entity material) {
    const std::string described = "deformable " + world::describe(entity);
    const auto state = world.get<physics::DeformableState>(entity);
    if (!state || state->get().render == nullptr) {
        return Err(described + " has no state yet; the physics System steps it first");
    }
    const physics::DeformableRender &render = *state->get().render;
    std::vector<geometry::PointIndex> corners;
    corners.reserve(render.triangles.size());
    std::vector<Eigen::Vector2f> uvs;
    uvs.reserve(render.triangles.size());
    for (const u32 point : render.triangles) {
        corners.emplace_back(point);
        uvs.push_back(render.uvs[point]);
    }
    const std::vector<u32> sizes(render.triangles.size() / 3, 3U);
    auto mesh = geometry::SurfaceMesh::fromPolygons(render.positions, sizes, corners);
    if (!mesh) {
        return Err(described + ": " + std::move(mesh).unwrap_err());
    }
    auto uv = mesh.unwrap().attributes().writable(geometry::attributes::uv0);
    if (!uv) {
        return Err(described + ": " + std::move(uv).unwrap_err());
    }
    uv.unwrap().get() = std::move(uvs);
    auto geometry = buildDeformedGeometry(std::move(mesh).unwrap(), render.embedding);
    if (!geometry) {
        return Err(described + ": " + std::move(geometry).unwrap_err());
    }
    auto pose = localPose(world, entity, state->get());
    if (!pose) {
        return Err(std::move(pose).unwrap_err());
    }
    auto record = Mesh::spawn(world, "deformable", entity, std::move(geometry).unwrap());
    if (!record) {
        return Err(std::move(record).unwrap_err());
    }
    MeshRenderer renderer{record.unwrap().entity(), {}};
    if (material.valid()) {
        renderer.materials.emplace(0, material);
    }
    for (auto set :
         {world.set(entity, Deformation{std::move(pose).unwrap()}), world.set(entity, std::move(renderer))}) {
        if (!set) {
            return Err(std::move(set).unwrap_err());
        }
    }
    return record;
}

DeformablePoses::DeformablePoses(world::World &world) : states_(world.cursor<physics::DeformableState>()) {}

Result<Unit, std::string> DeformablePoses::run(Context &world, const world::Clock &) {
    const world::Changes changes = world.changes(states_);
    std::vector<world::Entity> moved = changes.added;
    moved.insert(moved.end(), changes.changed.begin(), changes.changed.end());
    for (const world::Entity entity : moved) {
        const auto state = world.get<physics::DeformableState>(entity);
        if (!state || !world.has<Deformation>(entity)) {
            continue;
        }
        auto pose = localPose(world, entity, state->get());
        if (!pose) {
            return Err(std::move(pose).unwrap_err());
        }
        if (auto set = world.set(entity, Deformation{std::move(pose).unwrap()}); !set) {
            return set;
        }
    }
    return Ok(unit);
}

} // namespace vernon
