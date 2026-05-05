#include "procedual_generator/landscape.h"

#include <gtest/gtest.h>

using namespace vernon;

TEST(LandscapeGenerationTest, MeshOnlyCellsDoNotRequireSurfaceSamples) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, 2);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    TerrainCell cell;
    cell.second.emplace_back(
        MeshMetaData{TerrainMeshKind::Building, 0.0F, Eigen::Vector3f::Ones(), Eigen::Matrix3f::Identity()});

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    cells.emplace(std::pair<u32, u32>{0, 0}, std::move(cell));

    std::unordered_set<TerrainChunkId> indices;
    landscape->fromTerrainCells(cells, indices);

    EXPECT_FALSE(indices.empty());
}
