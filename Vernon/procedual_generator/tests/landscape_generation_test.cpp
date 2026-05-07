#include "procedual_generator/landscape.h"

#include <gtest/gtest.h>

using namespace vernon;

namespace {

constexpr f64 k_packet_latitude = 31.181717499614038;
constexpr f64 k_packet_longitude = 121.63248786729652;
constexpr f64 k_packet_altitude = 7.552776395748062;
constexpr f64 k_sample_depth_meters = 10.0;
constexpr f64 k_vector_tolerance = 1e-6;
constexpr f32 k_repeated_mesh_center_height = 2.0F;
constexpr f32 k_repeated_mesh_size = 2.0F;
constexpr u32 k_test_resolution_power = 2;
constexpr u32 k_test_resolution = 1 << k_test_resolution_power;
constexpr u32 k_max_meshes_per_chunk = 15;
constexpr f32 k_mesh_only_center_height = 4.0F;
constexpr f32 k_mesh_only_height = 2.0F;
constexpr f32 k_mesh_only_confidence = 0.05F;

constexpr f64 k_camera_r00 = 0.7195727825164795;
constexpr f64 k_camera_r01 = -0.4240395426750183;
constexpr f64 k_camera_r02 = 0.5499140620231628;
constexpr f64 k_camera_r10 = -0.6908624172210693;
constexpr f64 k_camera_r11 = -0.3571278750896454;
constexpr f64 k_camera_r12 = 0.6286244988441467;
constexpr f64 k_camera_r20 = -0.07017200440168381;
constexpr f64 k_camera_r21 = -0.8322560787200928;
constexpr f64 k_camera_r22 = -0.5499324798583984;

void expectVectorNear(const Eigen::Vector3d &actual, const Eigen::Vector3d &expected, f64 tolerance) {
    EXPECT_NEAR(actual.x(), expected.x(), tolerance);
    EXPECT_NEAR(actual.y(), expected.y(), tolerance);
    EXPECT_NEAR(actual.z(), expected.z(), tolerance);
}

u32 countMeshes(const TerrainChunk &chunk) {
    u32 count = 0;
    for (const auto &entry : chunk.meshes) {
        count += static_cast<u32>(entry.second.size());
    }
    return count;
}

} // namespace

TEST(LandscapeGenerationTest, MeshOnlyCellsDoNotRequireSurfaceSamples) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, 2);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    TerrainCell cell;
    cell.second.emplace_back(MeshMetaData{TerrainMeshKind::Building, k_mesh_only_center_height, 0.0F,
                                          Eigen::Vector3f(1.0F, 1.0F, k_mesh_only_height)});

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    cells.emplace(std::pair<u32, u32>{0, 0}, std::move(cell));

    std::unordered_set<TerrainChunkId> indices;
    landscape->fromTerrainCells(cells, indices);

    EXPECT_FALSE(indices.empty());
    const TerrainChunk &chunk = landscape->loadChunk(utils::QuadNodeIndex{2, 0, 0});
    EXPECT_FLOAT_EQ(chunk.height_map(0, 0), k_mesh_only_center_height - (k_mesh_only_height * 0.5F));
    EXPECT_FLOAT_EQ(chunk.confidence(0, 0), k_mesh_only_confidence);
}

TEST(LandscapeGenerationTest, RepeatedMeshKindInSameCellDoesNotDuplicateExistingMesh) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, 2);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    TerrainCell cell;
    cell.second.emplace_back(MeshMetaData{TerrainMeshKind::Building, 1.0F, 0.0F, Eigen::Vector3f::Ones()});

    TerrainCell same_kind_cell;
    same_kind_cell.second.emplace_back(MeshMetaData{TerrainMeshKind::Building, k_repeated_mesh_center_height, 0,
                                                    Eigen::Vector3f::Constant(k_repeated_mesh_size)});

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    cells.emplace(std::pair<u32, u32>{0, 0}, std::move(cell));
    std::unordered_map<std::pair<u32, u32>, TerrainCell> same_kind_cells;
    same_kind_cells.emplace(std::pair<u32, u32>{0, 0}, std::move(same_kind_cell));

    std::unordered_set<TerrainChunkId> indices;
    landscape->fromTerrainCells(cells, indices);
    indices.clear();
    landscape->fromTerrainCells(same_kind_cells, indices);

    const TerrainChunk &chunk = landscape->loadChunk(utils::QuadNodeIndex{2, 0, 0});
    auto mesh_iter = chunk.meshes.find(std::pair<u32, u32>{0, 0});
    ASSERT_NE(mesh_iter, chunk.meshes.end());
    EXPECT_EQ(mesh_iter->second.size(), 1);
}

TEST(LandscapeGenerationTest, MeshCountDoesNotExceedChunkLimit) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, k_test_resolution_power);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    for (u32 row = 0; row < k_test_resolution; ++row) {
        for (u32 col = 0; col < k_test_resolution; ++col) {
            TerrainCell cell;
            cell.second.emplace_back(MeshMetaData{TerrainMeshKind::Building, 0.0F, 0.0F, Eigen::Vector3f::Ones()});
            cells.emplace(std::pair<u32, u32>{row, col}, std::move(cell));
        }
    }

    std::unordered_set<TerrainChunkId> indices;
    landscape->fromTerrainCells(cells, indices);

    const TerrainChunk &chunk = landscape->loadChunk(utils::QuadNodeIndex{2, 0, 0});
    EXPECT_EQ(countMeshes(chunk), k_max_meshes_per_chunk);
}

TEST(LandscapeGenerationTest, ConvertsEnuPointToEcefWithoutApplyingCameraPoseAgain) {
    constexpr f64 earth_radius = 6371000.0;
    GlobalPosition anchor{k_packet_latitude, k_packet_longitude, k_packet_altitude};

    Eigen::Matrix3d camera_rotation;
    camera_rotation << k_camera_r00, k_camera_r01, k_camera_r02, k_camera_r10, k_camera_r11, k_camera_r12, k_camera_r20,
        k_camera_r21, k_camera_r22;

    const Eigen::Vector3d enu_point = camera_rotation * Eigen::Vector3d(0.0, 0.0, k_sample_depth_meters);
    const Eigen::Vector3d expected =
        anchor.gpsToUnit() * (earth_radius + anchor.altitude) + anchor.getENUBasis() * enu_point;

    expectVectorNear(anchor.localToEcef(earth_radius, enu_point), expected, k_vector_tolerance);
}
