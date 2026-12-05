#include "model/deformable_mesh.h"

#include "model/mesh_build.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_set>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

/// `positions` in `entity`'s frame.
template <typename Access>
Result<std::shared_ptr<const render::DeformedPose>, std::string>
localPose(const Access &world, world::Entity entity, const std::vector<Eigen::Vector3d> &positions) {
    Rigid local_from_world;
    if (const auto placed = world.template get<WorldFromLocal>(entity)) {
        const auto rigid = transformAs<Rigid>(placed->get().transform);
        if (!rigid) {
            return Err(world::describe(entity) + " is not placed by a rigid transform");
        }
        local_from_world = rigid->get().inverse();
    }
    std::vector<Eigen::Vector3f> particles(positions.size());
    std::transform(
        positions.begin(), positions.end(), particles.begin(),
        [&](const Eigen::Vector3d &point) -> Eigen::Vector3f { return local_from_world.mapPoint(point).cast<f32>(); });
    return Ok(std::make_shared<const render::DeformedPose>(std::move(particles)));
}

/// The entities whose rows the cursor reports added or changed.
template <typename T, typename Context> std::vector<world::Entity> moved(Context &world, world::ChangeCursor<T> &rows) {
    world::Changes changes = world.changes(rows);
    std::vector<world::Entity> entities = std::move(changes.added);
    entities.insert(entities.end(), changes.changed.begin(), changes.changed.end());
    return entities;
}

/// Gives `drawn`, which draws a `Deformation`, the pose of `positions` in its frame.
template <typename Context>
Result<Unit, std::string> pose(Context &world, world::Entity drawn, const std::vector<Eigen::Vector3d> &positions) {
    if (!world.template has<Deformation>(drawn)) {
        return Ok(unit);
    }
    auto local = localPose(world, drawn, positions);
    if (!local) {
        return Err(std::move(local).unwrap_err());
    }
    return world.set(drawn, Deformation{std::move(local).unwrap()});
}

/// Spawns the mesh record of `geometry` owned by `entity`, and gives the entity a renderer of it with `materials` by
/// slot and the `Deformation` of `pose`.
Result<Mesh, std::string> drawPosed(world::World &world, world::Entity entity, const std::string &name,
                                    render::Geometry geometry, std::shared_ptr<const render::DeformedPose> pose,
                                    const std::map<u32, world::Entity> &materials) {
    auto record = Mesh::spawn(world, name, entity, std::move(geometry));
    if (!record) {
        return Err(std::move(record).unwrap_err());
    }
    MeshRenderer renderer{record.unwrap().entity(), {}};
    for (const auto &[slot, material] : materials) {
        if (material.valid()) {
            renderer.materials.emplace(slot, material);
        }
    }
    for (auto set : {world.set(entity, Deformation{std::move(pose)}), world.set(entity, std::move(renderer))}) {
        if (!set) {
            return Err(std::move(set).unwrap_err());
        }
    }
    return record;
}

} // namespace

DeformablePoses::DeformablePoses(world::World &world)
    : deformables_(world.cursor<physics::DeformableState>()), deformed_(world.cursor<DeformedBy>()),
      continua_(world.cursor<physics::ContinuumState>()) {}

Result<Unit, std::string> DeformablePoses::run(Context &world, const world::Clock &) {
    std::vector<world::Entity> drawn = moved(world, deformed_);
    for (const world::Entity deformable : moved(world, deformables_)) {
        const std::vector<world::Entity> &parts = world.sources<DeformedBy>(deformable);
        drawn.insert(drawn.end(), parts.begin(), parts.end());
    }
    std::unordered_set<world::Entity> posed_once;
    for (const world::Entity part : drawn) {
        const auto by = world.get<DeformedBy>(part);
        if (!by || !posed_once.insert(part).second) {
            continue;
        }
        const auto state = world.get<physics::DeformableState>(by->get().deformable);
        if (!state) {
            continue;
        }
        if (auto posed = pose(world, part, state->get().positions); !posed) {
            return Err(world::describe(part) + ": " + posed.unwrap_err());
        }
    }
    for (const world::Entity continuum : moved(world, continua_)) {
        const auto state = world.get<physics::ContinuumState>(continuum);
        if (!state) {
            continue;
        }
        if (auto posed = pose(world, continuum, state->get().positions); !posed) {
            return Err(world::describe(continuum) + ": " + posed.unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Mesh, std::string> drawContinuum(world::World &world, world::Entity entity, f32 radius,
                                        const std::map<u32, world::Entity> &materials) {
    const std::string described = "continuum " + world::describe(entity);
    const auto state = world.get<physics::ContinuumState>(entity);
    if (!state || state->get().kinds == nullptr) {
        return Err(described + " has no state yet; the physics System steps it first");
    }
    if (!(radius > 0.0F)) {
        return Err(described + " draws its points of a positive radius");
    }
    const std::vector<i32> &kinds = *state->get().kinds;
    // An octahedron's corners along +x, -x, +y, -y, +z and -z; face (a, b, c) of each octant winds outward.
    const std::array<Eigen::Vector3f, 6> axes{Eigen::Vector3f::UnitX(), -Eigen::Vector3f::UnitX(),
                                              Eigen::Vector3f::UnitY(), -Eigen::Vector3f::UnitY(),
                                              Eigen::Vector3f::UnitZ(), -Eigen::Vector3f::UnitZ()};
    const std::array<std::array<u32, 3>, 8> faces{
        {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}}};
    const usize points = kinds.size();
    std::vector<Eigen::Vector3f> offsets;
    offsets.reserve(points * axes.size());
    std::vector<u32> owners;
    owners.reserve(points * axes.size());
    std::vector<geometry::PointIndex> corners;
    corners.reserve(points * faces.size() * 3);
    std::vector<Eigen::Vector3f> normals;
    normals.reserve(points * faces.size() * 3);
    std::vector<Eigen::Vector4f> tangents;
    tangents.reserve(points * faces.size() * 3);
    std::vector<u32> slots;
    slots.reserve(points * faces.size());
    for (usize p = 0; p < points; ++p) {
        if (kinds[p] < 0) {
            return Err(described + ": point " + std::to_string(p) + " has no material kind");
        }
        const auto base = static_cast<u32>(p * axes.size());
        for (const Eigen::Vector3f &axis : axes) {
            offsets.push_back(axis * radius);
            owners.push_back(static_cast<u32>(p));
        }
        for (const std::array<u32, 3> &face : faces) {
            for (const u32 corner : face) {
                corners.emplace_back(base + corner);
                const Eigen::Vector3f &normal = axes[corner];
                const Eigen::Vector3f helper =
                    std::abs(normal.z()) < 0.5F ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitX();
                const Eigen::Vector3f tangent = helper.cross(normal).normalized();
                normals.push_back(normal);
                tangents.emplace_back(tangent.x(), tangent.y(), tangent.z(), 1.0F);
            }
            slots.push_back(static_cast<u32>(kinds[p]));
        }
    }
    const std::vector<u32> sizes(slots.size(), 3U);
    auto mesh = geometry::SurfaceMesh::fromPolygons(offsets, sizes, corners);
    if (!mesh) {
        return Err(described + ": " + std::move(mesh).unwrap_err());
    }
    geometry::MeshAttributes &store = mesh.unwrap().attributes();
    auto normal = store.writable(geometry::attributes::normal);
    auto tangent = store.writable(geometry::attributes::tangent);
    auto uv = store.writable(geometry::attributes::uv0);
    auto slot = store.writable(geometry::attributes::material_slot);
    if (!normal || !tangent || !uv || !slot) {
        return Err(described + ": its mesh takes no corner normals, tangents, uvs or face slots");
    }
    normal.unwrap().get() = std::move(normals);
    tangent.unwrap().get() = std::move(tangents);
    uv.unwrap().get().assign(corners.size(), Eigen::Vector2f::Zero());
    slot.unwrap().get() = std::move(slots);
    auto geometry = buildParticleGeometry(std::move(mesh).unwrap(), std::move(owners), static_cast<u32>(points));
    if (!geometry) {
        return Err(described + ": " + std::move(geometry).unwrap_err());
    }
    auto pose = localPose(world, entity, state->get().positions);
    if (!pose) {
        return Err(described + ": " + std::move(pose).unwrap_err());
    }
    return drawPosed(world, entity, "continuum", std::move(geometry).unwrap(), std::move(pose).unwrap(), materials);
}

} // namespace vernon
