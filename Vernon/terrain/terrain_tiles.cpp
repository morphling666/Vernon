#include "terrain/terrain_tiles.h"

#include "scene/render_records.h"
#include "world/transform_hierarchy.h"
#include "world/transient.h"

#include <algorithm>
#include <memory>
#include <utility>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

constexpr f32 min_skirt_depth = 5.0F;

static_assert(terrain_still_flow == render::terrain_patch_still_flow &&
                  terrain_max_flow_speed == render::terrain_patch_max_flow_speed &&
                  terrain_max_water_depth == render::terrain_patch_max_water_depth,
              "tiles hand their water to patches as coded");

} // namespace

Result<TerrainCamera, std::string> terrainCamera(world::World &world, world::Entity camera, world::Entity space,
                                                 std::array<u32, 2> extent) {
    auto cast = Camera::cast(world, camera);
    if (!cast) {
        return Err(std::move(cast).unwrap_err());
    }
    const Camera placed = std::move(cast).unwrap();
    SpaceTransform space_from_camera = placed.worldFromCamera();
    if (space.valid()) {
        auto relative = destinationFromSource(world, space, camera);
        if (!relative) {
            return Err("the terrain space " + world::describe(space) + " is not placed");
        }
        space_from_camera = std::move(relative).value();
    }
    const auto rigid = transformAs<Rigid>(space_from_camera);
    if (!rigid) {
        return Err("camera " + world::describe(camera) + " is not placed rigidly in terrain space");
    }
    const CameraLens &optics = placed.lens();
    return Ok(TerrainCamera{rigid->get(), optics.vertical_fov, optics.z_near, optics.z_far, static_cast<f64>(extent[0]),
                            static_cast<f64>(extent[1])});
}

Eigen::Vector2d terrainCellCenter(f64 u, f64 v, f64 tiles) {
    return {(((u + 0.5) / tiles) * 2.0) - 1.0, (((v + 0.5) / tiles) * 2.0) - 1.0};
}

world::Entity spawnTerrainRoot(world::World &world, const std::string &name, world::Entity parent) {
    const world::Entity root = spawnPart(world, name, parent, Rigid{});
    world.set(root, world::Transient{}).expect("a terrain root is alive");
    return root;
}

world::Entity spawnTerrainMaterial(world::World &world, world::Entity root, MaterialRef material) {
    if (material == nullptr) {
        return {};
    }
    return Material::spawn(world, "terrain material", root, std::move(material))
        .expect("a terrain root is alive")
        .entity();
}

Result<render::TerrainPatch, std::string> terrainTileCells(const std::string &name, const TerrainTile &tile) {
    const Eigen::MatrixXf &cells = tile.height_map;
    const auto resolution = static_cast<u32>(cells.rows());
    if (resolution == 0 || cells.cols() != cells.rows() || tile.layer_weight.rows() != terrain_layer_num ||
        tile.layer_weight.cols() != cells.size()) {
        return Err(name + " lacks a square height map with a weight column per cell");
    }
    render::TerrainPatch patch;
    patch.resolution = resolution;
    const f64 side = resolution;
    patch.heights.reserve(static_cast<usize>(resolution + 1) * (resolution + 1));
    for (u32 row = 0; row <= resolution; ++row) {
        for (u32 column = 0; column <= resolution; ++column) {
            patch.heights.push_back(sampleTileHeight(cells, column / side, row / side));
        }
    }
    const auto weight = [&](TerrainLayerKind kind, Eigen::Index cell) {
        return tile.layer_weight(static_cast<Eigen::Index>(kind), cell);
    };
    patch.layer_weights.resize(cells.size());
    for (Eigen::Index cell = 0; cell < cells.size(); ++cell) {
        patch.layer_weights[cell] = {weight(TerrainLayerKind::Pavement, cell), weight(TerrainLayerKind::Grass, cell),
                                     weight(TerrainLayerKind::Sand, cell), weight(TerrainLayerKind::Water, cell)};
    }
    if (tile.water.size() > 0) {
        if (tile.water.rows() != terrain_water_channels || tile.water.cols() != cells.size()) {
            return Err(name + " has water that is not flow and depth per cell");
        }
        patch.water.resize(cells.size());
        for (Eigen::Index cell = 0; cell < cells.size(); ++cell) {
            patch.water[cell] = {tile.water(0, cell), tile.water(1, cell), tile.water(2, cell), 0};
        }
    }
    patch.skirt_depth = std::max(cells.maxCoeff() - cells.minCoeff(), min_skirt_depth);
    return Ok(std::move(patch));
}

Result<Eigen::Vector3d, std::string> drawTerrainTile(world::World &world, world::Entity root, world::Entity material,
                                                     const std::string &name, render::TerrainPatch patch,
                                                     world::Entity &entity) {
    const auto shared = std::make_shared<const render::TerrainPatch>(std::move(patch));
    auto geometry = render::makeGeometry(render::terrainGeometry(shared));
    if (!geometry) {
        return Err(name + ": " + geometry.unwrap_err());
    }
    const Eigen::Vector3d origin = render::terrainPatchOrigin(*shared);
    const Rigid root_from_tile = Rigid::from({}, origin).expect("a patch origin is finite");
    if (entity.valid()) {
        const world::Entity mesh = world.get<MeshRenderer>(entity).expect("a tile draws its patch").get().mesh;
        Mesh::cast(world, mesh)
            .expect("a tile owns its patch")
            .set(std::move(geometry).unwrap())
            .expect("a patch stays static");
        world.set(entity, ParentFromLocal{root, root_from_tile}).expect("a tile takes its transform");
        return Ok(origin);
    }
    entity = spawnPart(world, name, root, root_from_tile);
    const Mesh mesh = Mesh::spawn(world, name, entity, std::move(geometry).unwrap()).expect("a new tile is alive");
    MeshRenderer renderer{mesh.entity(), {}};
    if (material.valid()) {
        renderer.materials.emplace(0, material);
    }
    world.set(entity, std::move(renderer)).expect("a tile takes its renderer");
    return Ok(origin);
}

} // namespace vernon
