#ifndef VERNON_SCENE_TERRAIN_TILES_H
#define VERNON_SCENE_TERRAIN_TILES_H

#include "procedual_generator/landscape.h"
#include "render/scene/terrain_patch.h"
#include "scene/frame_inputs.h"
#include "scene/model.h"
#include "world/world.h"

#include <array>
#include <string>

namespace vernon {

/// The terrain camera of entity `camera`, a `Camera`, drawing an image of `extent` pixels from where it is placed in
/// terrain space: `space`'s local space, or world space for none. An error unless the camera is placed rigidly there.
Result<TerrainCamera, std::string> terrainCamera(world::World &world, world::Entity camera, world::Entity space,
                                                 std::array<u32, 2> extent);

/// The face point (a, b) of the center of tile or cell (u, v) on a face of `tiles` per side.
Eigen::Vector2d terrainCellCenter(f64 u, f64 v, f64 tiles);

/// A terrain's root under `parent`, tagged `Transient` so scene files never save its tiles.
world::Entity spawnTerrainRoot(world::World &world, const std::string &name, world::Entity parent);

/// The record a terrain's tiles draw `material` with, owned by its root; none for a null material.
world::Entity spawnTerrainMaterial(world::World &world, world::Entity root, MaterialRef material);

/// The grid of a patch drawing `tile`, named `name`, with no surface placement yet: a vertex samples the tile's
/// per-cell heights bilinearly at its uv, clamped to the edge cells, and a cell weights layers 1 to 4 by the tile's
/// pavement, grass, sand and water weights, leaving dirt to layer 0.
Result<render::TerrainPatch, std::string> terrainTileCells(const std::string &name, const TerrainTile &tile);

/// Draws `patch` by the mesh of tile `entity` at the patch's origin under `root`, with `material` or the default lit
/// one for none, spawning the tile, named `name`, when `entity` is none. Returns the origin, in the root's space.
Result<Eigen::Vector3d, std::string> drawTerrainTile(world::World &world, world::Entity root, world::Entity material,
                                                     const std::string &name, render::TerrainPatch patch,
                                                     world::Entity &entity);

} // namespace vernon

#endif
