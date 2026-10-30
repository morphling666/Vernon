#ifndef VERNON_RENDER_TERRAIN_PATCH_H
#define VERNON_RENDER_TERRAIN_PATCH_H

#include "render/scene/geometry_kind.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Geometry>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// The largest grid a patch may have per side: its heights and weights are one texture each.
inline constexpr u32 max_terrain_resolution = 1024;

/// `TerrainPatch::water`'s coding; geometry.py's `TerrainSurfaceData.water` decodes it.
inline constexpr u8 terrain_patch_still_flow = 128;
inline constexpr f32 terrain_patch_max_flow_speed = 2.0F;
inline constexpr f32 terrain_patch_max_water_depth = 4.0F;
/// A dry cell's water.
inline constexpr std::array<u8, 4> terrain_patch_dry_water{terrain_patch_still_flow, terrain_patch_still_flow, 0, 0};

/// The surface a patch's grid is displaced above.
enum class TerrainSurface : u8 {
    /// Face point (a, b) is projected onto the sphere of `TerrainPatch::radius`.
    Sphere,
    /// Face point (a, b) lies at (a * col(0) + b * col(1)) * `TerrainPatch::radius`, on the plane through the face
    /// frame's origin normal to col(2).
    Plane,
};

/// One square of a cube-sphere face, or of a plane, drawn as a grid displaced above its surface. Grid vertex (column,
/// row) lies at face point (a, b) = center + (column / resolution - 1/2, row / resolution - 1/2) * extent, placed on
/// the surface.
struct TerrainPatch {
    TerrainSurface surface{TerrainSurface::Sphere};
    /// Columns: the face's a and b axes and its outward normal, orthonormal with a x b = normal. Face point (a, b) lies
    /// along a * col(0) + b * col(1) + col(2).
    Eigen::Matrix3d face = Eigen::Matrix3d::Identity();
    /// The patch center (a, b); the patch lies within the face's [-1, 1] square.
    Eigen::Vector2d center = Eigen::Vector2d::Zero();
    /// The side length in a and in b.
    f64 extent{};
    /// The sphere's radius, or on a plane the meters per unit of a and of b.
    f64 radius{};
    /// Grid cells per side.
    u32 resolution{};
    /// The height above the surface of grid vertex (column, row), at row * (resolution + 1) + column.
    std::vector<f32> heights;
    /// Per grid cell (column, row), at row * resolution + column: the weights of layers 1 to 4 of the terrain
    /// material; layer 0 takes what their sum leaves.
    std::vector<std::array<u8, 4>> layer_weights;
    /// Indexed like `layer_weights`, or empty where every cell is dry: the water's velocity along the face's a and b
    /// axes, each coded 128 + 127 * speed / `terrain_patch_max_flow_speed`, then its depth below its surface, coded
    /// 255 * depth / `terrain_patch_max_water_depth`; the fourth byte is unused.
    std::vector<std::array<u8, 4>> water;
    /// How far the skirt hanging from the patch's edges reaches below them, hiding cracks to coarser neighbours.
    f32 skirt_depth{};
};

Result<Unit, std::string> validateTerrainPatch(const TerrainPatch &patch);

/// The patch center's point on its surface, in the frame the face axes are given in.
Eigen::Vector3d terrainPatchOrigin(const TerrainPatch &patch);

/// The point `height` above the surface at grid coordinates (column, row), relative to `terrainPatchOrigin`: what
/// geometry.py's `patch_point` computes on the device.
Eigen::Vector3d terrainPatchPoint(const TerrainPatch &patch, f64 column, f64 row, f64 height);

/// The heights the device draws: one 8-bit code per grid vertex, spanning the patch's lowest to highest height. A code
/// decodes to min + code / 255 * (max - min), as geometry.py's `Terrain.height` does, so the extremes decode exactly.
struct TerrainHeightCodes {
    f32 min{};
    f32 max{};
    /// Indexed like `TerrainPatch::heights`.
    std::vector<u8> codes;

    f32 height(usize vertex) const;
};

TerrainHeightCodes encodeTerrainHeights(const TerrainPatch &patch);

/// Bounds of the grid and its skirt at their decoded heights, relative to `terrainPatchOrigin`.
geometry::AxisAlignedBound3f terrainPatchBounds(const TerrainPatch &patch);

/// The grid every patch of one resolution draws. A vertex carries no position, only its (column, row, skirt)
/// coordinates; the vertex stage places it from the patch's heights. The (resolution + 1)^2 grid vertices come row by
/// row, then one skirt vertex below each edge vertex, counterclockwise from (0, 0). Triangles wind counterclockwise
/// seen from outside the sphere.
struct TerrainGrid {
    std::vector<Eigen::Vector3f> coordinates;
    std::vector<u32> indices;
};

TerrainGrid makeTerrainGrid(u32 resolution);

u32 terrainGridIndexCount(u32 resolution);

/// The input of the Terrain kind, whose row has one section of slot 0 drawing its grid and skirt and bounds relative
/// to `terrainPatchOrigin`.
struct TerrainInput : GeometryInput {
    explicit TerrainInput(std::shared_ptr<const TerrainPatch> patch) : patch(std::move(patch)) {}

    std::shared_ptr<const TerrainPatch> patch;
};

GeometryKindId terrainKind();
GeometryDesc terrainGeometry(std::shared_ptr<const TerrainPatch> patch);
/// The patch `geometry` was made of; null for a kind not made of a `TerrainInput`.
std::shared_ptr<const TerrainPatch> geometryPatch(const Geometry &geometry);

} // namespace vernon::render

#endif