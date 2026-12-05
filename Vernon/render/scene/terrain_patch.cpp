#include "render/scene/terrain_patch.h"

#include "render/scene/builtin_geometry_kinds.h"

#include <algorithm>
#include <cmath>

namespace vernon::render {
namespace {

// Face axes come from exact cube-face tables or a rotation of them; this only rejects frames that are not one.
constexpr f64 frame_tolerance = 1.0e-9;

bool finite(const std::vector<f32> &values) {
    return std::all_of(values.begin(), values.end(), [](f32 value) { return std::isfinite(value); });
}

Eigen::Vector3d facePoint(const TerrainPatch &patch, f64 a, f64 b) { return patch.face * Eigen::Vector3d(a, b, 1.0); }

u32 gridVertex(u32 resolution, u32 column, u32 row) { return (row * (resolution + 1)) + column; }

/// The edge vertices counterclockwise from (0, 0), each corner once.
std::vector<u32> edgeLoop(u32 resolution) {
    std::vector<u32> loop;
    loop.reserve(4 * static_cast<usize>(resolution));
    for (u32 column = 0; column < resolution; ++column) {
        loop.push_back(gridVertex(resolution, column, 0));
    }
    for (u32 row = 0; row < resolution; ++row) {
        loop.push_back(gridVertex(resolution, resolution, row));
    }
    for (u32 column = resolution; column > 0; --column) {
        loop.push_back(gridVertex(resolution, column, resolution));
    }
    for (u32 row = resolution; row > 0; --row) {
        loop.push_back(gridVertex(resolution, 0, row));
    }
    return loop;
}

constexpr const char *terrain_name = "frontend.python.engine.render.shader.geometry:Terrain";

class TerrainKind final : public GeometryKind {
public:
    TerrainKind() : GeometryKind(terrain_name, "frontend.python.engine.render.shader.geometry:TerrainSurfaceData") {}

    Result<GeometryContent, std::string> make(const GeometryInput &input) const override {
        const auto *terrain = dynamic_cast<const TerrainInput *>(&input);
        if (terrain == nullptr || terrain->patch == nullptr) {
            return Err(name() + " geometry is made of a TerrainInput with a patch");
        }
        auto valid = validateTerrainPatch(*terrain->patch);
        if (!valid) {
            return Err(std::move(valid).unwrap_err());
        }
        GeometryContent content;
        content.sections = {{0, terrainGridIndexCount(terrain->patch->resolution), 0}};
        content.bounds = terrainPatchBounds(*terrain->patch);
        return Ok(std::move(content));
    }
};

} // namespace

Result<Unit, std::string> validateTerrainPatch(const TerrainPatch &patch) {
    if (patch.resolution == 0 || patch.resolution > max_terrain_resolution) {
        return Err("Terrain patch resolution must be in [1, " + std::to_string(max_terrain_resolution) + "]");
    }
    if (!patch.face.allFinite() ||
        !(patch.face.transpose() * patch.face).isApprox(Eigen::Matrix3d::Identity(), frame_tolerance) ||
        patch.face.determinant() <= 0.0) {
        return Err("Terrain patch face axes must be orthonormal with a x b = normal");
    }
    if (!patch.center.allFinite() || !std::isfinite(patch.extent) || !(patch.extent > 0.0) ||
        patch.center.cwiseAbs().maxCoeff() + (patch.extent / 2.0) > 1.0 + frame_tolerance) {
        return Err("Terrain patch must be a square of positive extent within its face");
    }
    if (!std::isfinite(patch.radius) || !(patch.radius > 0.0)) {
        return Err("Terrain patch radius must be positive");
    }
    const usize side = patch.resolution + 1;
    if (patch.heights.size() != side * side || patch.layer_weights.size() != patch.resolution * patch.resolution) {
        return Err("Terrain patch needs a height per grid vertex and layer weights per grid cell");
    }
    if (!patch.water.empty() && patch.water.size() != patch.layer_weights.size()) {
        return Err("Terrain patch water must be empty or one per grid cell");
    }
    if (!finite(patch.heights) || !std::isfinite(patch.skirt_depth) || patch.skirt_depth < 0.0F) {
        return Err("Terrain patch heights must be finite and its skirt depth non-negative");
    }
    const f32 lowest = *std::min_element(patch.heights.begin(), patch.heights.end()) - patch.skirt_depth;
    if (patch.surface == TerrainSurface::Sphere && !(patch.radius + lowest > 0.0)) {
        return Err("Terrain patch reaches below the sphere's center");
    }
    return Ok(unit);
}

Eigen::Vector3d terrainPatchOrigin(const TerrainPatch &patch) {
    if (patch.surface == TerrainSurface::Plane) {
        return (patch.face.leftCols<2>() * patch.center) * patch.radius;
    }
    return facePoint(patch, patch.center.x(), patch.center.y()).normalized() * patch.radius;
}

Eigen::Vector3d terrainPatchPoint(const TerrainPatch &patch, f64 column, f64 row, f64 height) {
    const f64 cells = patch.resolution;
    const Eigen::Vector2d offset = (Eigen::Vector2d(column, row) / cells).array() - 0.5;
    if (patch.surface == TerrainSurface::Plane) {
        return (patch.face.leftCols<2>() * (offset * patch.extent) * patch.radius) + (patch.face.col(2) * height);
    }
    const Eigen::Vector2d point = patch.center + (offset * patch.extent);
    return (facePoint(patch, point.x(), point.y()).normalized() * (patch.radius + height)) - terrainPatchOrigin(patch);
}

f32 TerrainHeightCodes::height(usize vertex) const {
    return min + ((static_cast<f32>(codes[vertex]) / 255.0F) * (max - min));
}

TerrainHeightCodes encodeTerrainHeights(const TerrainPatch &patch) {
    TerrainHeightCodes encoded;
    const auto [lowest, highest] = std::minmax_element(patch.heights.begin(), patch.heights.end());
    encoded.min = *lowest;
    encoded.max = *highest;
    const f32 range = encoded.max - encoded.min;
    encoded.codes.reserve(patch.heights.size());
    for (const f32 height : patch.heights) {
        const f32 normalized = range > 0.0F ? (height - encoded.min) / range : 0.0F;
        encoded.codes.push_back(static_cast<u8>(std::lround(std::clamp(normalized, 0.0F, 1.0F) * 255.0F)));
    }
    return encoded;
}

geometry::AxisAlignedBound3f terrainPatchBounds(const TerrainPatch &patch) {
    const TerrainHeightCodes encoded = encodeTerrainHeights(patch);
    geometry::AxisAlignedBound3f bounds;
    const u32 side = patch.resolution + 1;
    for (u32 row = 0; row < side; ++row) {
        for (u32 column = 0; column < side; ++column) {
            const f64 height = encoded.height(gridVertex(patch.resolution, column, row));
            bounds.Union(Eigen::Vector3f(terrainPatchPoint(patch, column, row, height).cast<f32>()));
            const bool edge = row == 0 || column == 0 || row == patch.resolution || column == patch.resolution;
            if (edge) {
                bounds.Union(
                    Eigen::Vector3f(terrainPatchPoint(patch, column, row, height - patch.skirt_depth).cast<f32>()));
            }
        }
    }
    return bounds;
}

TerrainGrid makeTerrainGrid(u32 resolution) {
    TerrainGrid grid;
    const u32 side = resolution + 1;
    for (u32 row = 0; row < side; ++row) {
        for (u32 column = 0; column < side; ++column) {
            grid.coordinates.emplace_back(static_cast<f32>(column), static_cast<f32>(row), 0.0F);
        }
    }
    const std::vector<u32> loop = edgeLoop(resolution);
    const auto skirt_base = static_cast<u32>(grid.coordinates.size());
    for (const u32 edge : loop) {
        grid.coordinates.emplace_back(grid.coordinates[edge].x(), grid.coordinates[edge].y(), 1.0F);
    }
    grid.indices.reserve(terrainGridIndexCount(resolution));
    for (u32 row = 0; row < resolution; ++row) {
        for (u32 column = 0; column < resolution; ++column) {
            const u32 corner = gridVertex(resolution, column, row);
            const u32 right = corner + 1;
            const u32 up = corner + side;
            grid.indices.insert(grid.indices.end(), {corner, right, up + 1, corner, up + 1, up});
        }
    }
    // Walking the loop counterclockwise, the patch lies to the left, so this order faces each skirt quad outward.
    const auto loop_size = static_cast<u32>(loop.size());
    for (u32 index = 0; index < loop_size; ++index) {
        const u32 next = (index + 1) % loop_size;
        const u32 edge = loop[index];
        const u32 next_edge = loop[next];
        const u32 skirt = skirt_base + index;
        const u32 next_skirt = skirt_base + next;
        grid.indices.insert(grid.indices.end(), {edge, next_skirt, next_edge, edge, skirt, next_skirt});
    }
    return grid;
}

u32 terrainGridIndexCount(u32 resolution) { return 6 * resolution * (resolution + 4); }

namespace detail {

std::unique_ptr<const GeometryKind> makeTerrainKind() { return std::make_unique<TerrainKind>(); }

} // namespace detail

GeometryKindId terrainKind() {
    static const GeometryKindId kind = geometryKind(terrain_name).expect("built-in kinds are registered");
    return kind;
}

GeometryDesc terrainGeometry(std::shared_ptr<const TerrainPatch> patch) {
    return {terrainKind(), std::make_shared<const TerrainInput>(std::move(patch)), GeometryUsage::Static};
}

std::shared_ptr<const TerrainPatch> geometryPatch(const Geometry &geometry) {
    const auto input = geometry.inputAs<TerrainInput>();
    return input ? input->get().patch : nullptr;
}

} // namespace vernon::render