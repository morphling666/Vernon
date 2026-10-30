#include "procedual_generator/landscape.h"

#include <array>
#include <chrono>
#include <fstream>
#include <gtest/gtest.h>
#include <iterator>

using namespace vernon;

namespace {

constexpr f64 k_packet_latitude = 31.181717499614038;
constexpr f64 k_packet_longitude = 121.63248786729652;
constexpr f64 k_packet_altitude = 7.552776395748062;
constexpr f64 k_sample_depth_meters = 10.0;
constexpr f64 k_vector_tolerance = 1e-6;
constexpr f32 k_repeated_mesh_size = 2.0F;
constexpr u32 k_test_resolution_power = 2;
constexpr u32 k_test_resolution = 1 << k_test_resolution_power;
constexpr u32 k_max_meshes_per_tile = k_max_meshes_per_terrain_tile;
constexpr f32 k_mesh_only_height = 2.0F;
constexpr f32 k_observed_height = 7.0F;
constexpr f32 k_observed_confidence = 0.8F;
constexpr f32 k_overwrite_height = 9.0F;
constexpr f32 k_overwrite_confidence = 0.4F;
constexpr u32 k_cube_face_count = 6;
constexpr u8 k_test_dirt_default_weight = 255;
constexpr u8 k_dense_tile_grass_weight = 190;
constexpr u8 k_dense_tile_dirt_weight = 65;
constexpr u32 k_dense_tile_pavement_col = 3;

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

Eigen::Vector3d expectedCubeFacePoint(u32 face, f64 cube_u, f64 cube_v) {
    switch (face) {
    case 0:
        return {1.0, cube_u, cube_v};
    case 1:
        return {-1.0, -cube_u, cube_v};
    case 2:
        return {-cube_u, 1.0, cube_v};
    case 3:
        return {cube_u, -1.0, cube_v};
    case 4:
        return {-cube_v, cube_u, 1.0};
    default:
        return {cube_v, cube_u, -1.0};
    }
}

u32 countMeshes(const TerrainTile &tile) {
    u32 count = 0;
    for (const auto &entry : tile.meshes) {
        count += static_cast<u32>(entry.second.size());
    }
    return count;
}

struct TestShopPayload {
    void serialize(BinarySerializer &serialier) const {
        serialier << item_id;
        serialier << stock;
        serialier << price;
    }

    void deserialize(BinaryDeserializer &deserializer) {
        deserializer >> item_id;
        deserializer >> stock;
        deserializer >> price;
    }

    std::string item_id;
    i32 stock{0};
    f32 price{0.0F};
};

} // namespace

TEST(LandscapeGenerationTest, CubeFacePermutationMatrixMatchesDocumentedFaceAxes) {
    Planet planet(1.0, 3, 2);
    constexpr f64 cube_u = 0.25;
    constexpr f64 cube_v = -0.5;

    for (u32 face = 0; face < k_cube_face_count; ++face) {
        expectVectorNear(planet.cubeFaceToXYZ<f64>(face, cube_u, cube_v), expectedCubeFacePoint(face, cube_u, cube_v),
                         0.0);
    }
}

TEST(LandscapeGenerationTest, MapToTileFractionalInvertsCubeFacePermutation) {
    Planet planet(1.0, 3, 2);
    constexpr u32 level = 4;
    constexpr f64 tiles = static_cast<f64>(1U << level);
    constexpr f64 cube_u = 0.375;
    constexpr f64 cube_v = -0.625;

    for (u32 face = 0; face < k_cube_face_count; ++face) {
        const Eigen::Vector3d direction = planet.cubeFaceToXYZ<f64>(face, cube_u, cube_v).normalized();
        const auto [mapped_face, cell_u, cell_v] = Planet::mapToTileFractional(direction, level);

        EXPECT_EQ(mapped_face, face);
        EXPECT_NEAR(cell_u, ((cube_u + 1.0) * 0.5) * tiles, 1e-9);
        EXPECT_NEAR(cell_v, ((cube_v + 1.0) * 0.5) * tiles, 1e-9);
    }
}

TEST(LandscapeGenerationTest, MeshOnlyCellsDoNotWriteTerrainSurfaceData) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, 2);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    TerrainCell cell;
    cell.second.emplace_back(MeshMetaData{"custom_tree", 1.0F, 0.0F});

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    cells.emplace(std::pair<u32, u32>{0, 0}, std::move(cell));

    std::unordered_set<TerrainTileId> indices;
    landscape->fromTerrainCells(cells, indices);

    EXPECT_FALSE(indices.empty());
    const TerrainTile &tile = landscape->loadTile(utils::QuadNodeIndex{2, 0, 0});
    EXPECT_FLOAT_EQ(tile.height_map(0, 0), 0.0F);
    EXPECT_FLOAT_EQ(tile.confidence(0, 0), 0.0F);
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Dirt), 0), k_test_dirt_default_weight);
    ASSERT_EQ(tile.meshes.at(std::pair<u32, u32>{0, 0}).size(), 1);
    EXPECT_EQ(tile.meshes.at(std::pair<u32, u32>{0, 0}).front().label, "custom_tree");
}

TEST(LandscapeGenerationTest, DenseLayerWeightTileWritesCompleteLeafTileWeights) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, k_test_resolution_power);

    Eigen::MatrixX<u8> weights = Eigen::MatrixX<u8>::Zero(terrain_layer_num, k_test_resolution * k_test_resolution);
    weights.row(static_cast<u32>(TerrainLayerKind::Grass)).setConstant(k_dense_tile_grass_weight);
    weights.row(static_cast<u32>(TerrainLayerKind::Dirt)).setConstant(k_dense_tile_dirt_weight);
    weights(static_cast<u32>(TerrainLayerKind::Pavement), k_dense_tile_pavement_col) = k_test_dirt_default_weight;
    weights(static_cast<u32>(TerrainLayerKind::Grass), k_dense_tile_pavement_col) = 0;
    weights(static_cast<u32>(TerrainLayerKind::Dirt), k_dense_tile_pavement_col) = 0;

    std::unordered_map<u32, std::unordered_set<TerrainTileId>> indices;
    planet.assignTileData(0, utils::QuadNodeIndex{2, 0, 0}, weights, Eigen::MatrixXf{}, {}, indices);

    ASSERT_EQ(indices[0].size(), 1);
    const TerrainTile &tile = planet.getLandscape(0)->loadTile(utils::QuadNodeIndex{2, 0, 0});
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Grass), 0), k_dense_tile_grass_weight);
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Dirt), 0), k_dense_tile_dirt_weight);
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Pavement), k_dense_tile_pavement_col),
              k_test_dirt_default_weight);
}

TEST(LandscapeGenerationTest, ObservedTerrainInfersUnknownHeightsOnlyWithoutConfidence) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, k_test_resolution_power);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    TerrainCell cell;
    cell.first.emplace_back(TerrainSurfaceCell{k_observed_height, k_observed_confidence, TerrainLayerKind::Grass});

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    cells.emplace(std::pair<u32, u32>{0, 0}, std::move(cell));

    std::unordered_set<TerrainTileId> indices;
    landscape->fromTerrainCells(cells, indices);
    // Leaf inference is height-only (see inferTouchedTerrainTiles).
    landscape->inferTouchedTerrainTiles(indices);

    const TerrainTile &tile = landscape->loadTile(utils::QuadNodeIndex{2, 0, 0});
    // Height floods to the unobserved neighbour, with confidence still 0.
    EXPECT_FLOAT_EQ(tile.height_map(1, 0), k_observed_height);
    EXPECT_FLOAT_EQ(tile.confidence(1, 0), 0.0F);

    // Layers are NOT flooded from the observed Grass cell: height-only
    // inference keeps the unobserved cell at the tile's Dirt default.
    const u32 inferred_col = 1;
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Grass), inferred_col), 0);
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Dirt), inferred_col), k_test_dirt_default_weight);
}

TEST(LandscapeGenerationTest, ObservedTerrainOverwritesPreviouslyInferredCells) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, k_test_resolution_power);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    TerrainCell seed_cell;
    seed_cell.first.emplace_back(TerrainSurfaceCell{k_observed_height, k_observed_confidence, TerrainLayerKind::Grass});
    std::unordered_map<std::pair<u32, u32>, TerrainCell> seed_cells;
    seed_cells.emplace(std::pair<u32, u32>{0, 0}, std::move(seed_cell));

    std::unordered_set<TerrainTileId> indices;
    landscape->fromTerrainCells(seed_cells, indices);

    TerrainCell overwrite_cell;
    overwrite_cell.first.emplace_back(
        TerrainSurfaceCell{k_overwrite_height, k_overwrite_confidence, TerrainLayerKind::Sand});
    std::unordered_map<std::pair<u32, u32>, TerrainCell> overwrite_cells;
    overwrite_cells.emplace(std::pair<u32, u32>{1, 0}, std::move(overwrite_cell));

    landscape->fromTerrainCells(overwrite_cells, indices);

    const TerrainTile &tile = landscape->loadTile(utils::QuadNodeIndex{2, 0, 0});
    EXPECT_FLOAT_EQ(tile.height_map(1, 0), k_overwrite_height);
    EXPECT_FLOAT_EQ(tile.confidence(1, 0), k_overwrite_confidence);

    const u32 overwritten_col = 1;
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Sand), overwritten_col), 255);
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Grass), overwritten_col), 0);
}

TEST(LandscapeGenerationTest, TerrainTileSerializationPreservesLayerWeights) {
    constexpr u32 resolution = 2;
    constexpr u32 dirt_col = 0;
    constexpr u32 water_col = 1;

    TerrainTile tile;
    tile.version = 1;
    tile.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
    tile.confidence = Eigen::MatrixXf::Zero(resolution, resolution);
    tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, resolution * resolution);
    tile.layer_weight(static_cast<u32>(TerrainLayerKind::Dirt), dirt_col) = k_test_dirt_default_weight;
    tile.layer_weight(static_cast<u32>(TerrainLayerKind::Water), water_col) = k_test_dirt_default_weight;

    BinarySerializer serializer;
    serializer << tile;
    BinaryDeserializer deserializer(serializer.str());

    TerrainTile restored;
    deserializer >> restored;

    EXPECT_EQ(restored.layer_weight(static_cast<u32>(TerrainLayerKind::Dirt), dirt_col), k_test_dirt_default_weight);
    EXPECT_EQ(restored.layer_weight(static_cast<u32>(TerrainLayerKind::Water), water_col), k_test_dirt_default_weight);
    EXPECT_EQ(restored.layer_weight(static_cast<u32>(TerrainLayerKind::Dirt), water_col), 0);
    EXPECT_EQ(restored.water.size(), 0);
}

TEST(LandscapeGenerationTest, TerrainTileSerializationRoundTripsWaterAndLoadsTilesWithout) {
    constexpr u32 resolution = 2;
    TerrainTile tile;
    tile.version = 3;
    tile.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
    tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, resolution * resolution);
    tile.field_ids.insert(7);
    tile.water = Eigen::MatrixX<u8>::Constant(terrain_water_channels, resolution * resolution, terrain_still_flow);
    tile.water(0, 1) = 255;
    tile.water(1, 3) = 1;
    tile.water(2, 2) = 40;

    BinarySerializer serializer;
    serializer << tile;
    BinaryDeserializer deserializer(serializer.str());
    TerrainTile restored;
    deserializer >> restored;
    EXPECT_EQ(restored.water, tile.water);
    EXPECT_EQ(restored.field_ids, tile.field_ids);

    // A tile baked before water data ends at its field ids.
    BinarySerializer old;
    old << tile.version << tile.height_map << tile.layer_weight << tile.meshes << tile.field_ids;
    BinaryDeserializer old_reader(old.str());
    TerrainTile old_tile;
    old_reader >> old_tile;
    EXPECT_EQ(old_tile.version, tile.version);
    EXPECT_EQ(old_tile.field_ids, tile.field_ids);
    EXPECT_EQ(old_tile.water.size(), 0);
}

TEST(LandscapeGenerationTest, TerrainTileSerializationRoundTripsMeshLabelsAndFieldIds) {
    constexpr u32 resolution = 2;

    TerrainTile tile;
    tile.version = 7;
    tile.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
    tile.confidence = Eigen::MatrixXf::Zero(resolution, resolution);
    tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, resolution * resolution);
    tile.layer_weight.row(static_cast<u32>(TerrainLayerKind::Dirt)).setConstant(k_test_dirt_default_weight);
    tile.meshes[{0, 0}].emplace_back(MeshMetaData{"tree_large_round_a", 1.25F, 0.5F});
    tile.meshes[{0, 1}].emplace_back(MeshMetaData{"tree_large_round_a", 0.75F, 1.5F});
    tile.meshes[{1, 0}].emplace_back(MeshMetaData{"user_defined_statue", 2.0F, 0.0F});
    tile.field_ids.insert(7);

    BinarySerializer serializer;
    serializer << tile;
    BinaryDeserializer deserializer(serializer.str());

    TerrainTile restored;
    deserializer >> restored;

    ASSERT_EQ(restored.meshes.at(std::pair<u32, u32>{0, 0}).size(), 1);
    EXPECT_EQ(restored.meshes.at(std::pair<u32, u32>{0, 0}).front().label, "tree_large_round_a");
    EXPECT_EQ(restored.meshes.at(std::pair<u32, u32>{0, 1}).front().label, "tree_large_round_a");
    EXPECT_EQ(restored.meshes.at(std::pair<u32, u32>{1, 0}).front().label, "user_defined_statue");
    EXPECT_NE(restored.field_ids.find(7), restored.field_ids.end());
}

TEST(LandscapeGenerationTest, MeshMetadataSerializationPreservesOptionalActorPayload) {
    const TestShopPayload shop_payload{"potion_health_small", 9, 12.5F};
    BinarySerializer payload_serializer;
    payload_serializer << shop_payload;

    MeshMetaData mesh{"shop_village_general", 1.0F, 0.25F};
    mesh.payload.archetype = "shop_village_general";
    mesh.payload.data = payload_serializer.str();

    BinarySerializer serializer;
    serializer << mesh;
    BinaryDeserializer deserializer(serializer.str());

    MeshMetaData restored;
    deserializer >> restored;

    EXPECT_EQ(restored.label, "shop_village_general");
    EXPECT_EQ(restored.payload.archetype, "shop_village_general");
    EXPECT_EQ(restored.payload.data, payload_serializer.str());

    BinaryDeserializer payload_deserializer(restored.payload.data);
    TestShopPayload restored_payload;
    payload_deserializer >> restored_payload;
    EXPECT_EQ(restored_payload.item_id, "potion_health_small");
    EXPECT_EQ(restored_payload.stock, 9);
    EXPECT_FLOAT_EQ(restored_payload.price, 12.5F);
}

TEST(LandscapeGenerationTest, PlanetAllocatesNumericSpawnFieldIdsAndStoresFieldsIndependently) {
    namespace fs = std::filesystem;
    constexpr f64 earth_radius = 6371000.0;
    const fs::path scratch_root = fs::temp_directory_path() / "vernon_spawn_field_global_store_test";
    fs::remove_all(scratch_root);
    fs::create_directories(scratch_root);

    Planet planet(earth_radius, 3, k_test_resolution_power, scratch_root);
    SpawnFieldMetaData field{
        0,
        "vegetation",
        "residential_edge",
        {SpawnFieldPoint{0, 0, 0}, SpawnFieldPoint{0, k_test_resolution, 0}},
        3.5F,
        12345U,
        {SpawnTypeMetaData{"grass_patch_b", 0.7F, 0.4F, 0.9F},
         SpawnTypeMetaData{"flower_yellow_single", 0.3F, 0.5F, 0.8F}},
        1.25F,
        42,
        0.6F,
    };
    std::unordered_map<u32, std::unordered_set<TerrainTileId>> indices;

    const SpawnFieldId field_id = planet.addSpawnField(0, field, {{0, 0}, {k_test_resolution, 0}}, indices);

    const auto leaf_lod = planet.lodNum() - 1;
    const TerrainTile &first_tile = planet.loadTile(0, utils::QuadNodeIndex{leaf_lod, 0, 0});
    const TerrainTile &second_tile = planet.loadTile(0, utils::QuadNodeIndex{leaf_lod, 1, 0});
    EXPECT_EQ(field_id, 1U);
    EXPECT_NE(first_tile.field_ids.find(field_id), first_tile.field_ids.end());
    EXPECT_NE(second_tile.field_ids.find(field_id), second_tile.field_ids.end());
    SpawnFieldMetaData stored;
    ASSERT_TRUE(planet.loadSpawnField(field_id, stored));
    EXPECT_EQ(stored.category, "vegetation");
    EXPECT_EQ(stored.field_id, field_id);
    ASSERT_EQ(stored.points.size(), 2);
    EXPECT_EQ(stored.points.front().fid, 0U);
    ASSERT_EQ(stored.spawn_types.size(), 2);
    EXPECT_EQ(stored.spawn_types.front().label, "grass_patch_b");
    const auto field_file_size_before_flush = fs::file_size(planet.getSpawnFieldStoragePath(field_id));

    std::vector<utils::QuadNodeIndex> changed;
    for (const TerrainTileId id : indices.at(0)) {
        changed.emplace_back(planet.getTileIndex(0, id));
    }
    planet.flush(0, changed);
    ASSERT_TRUE(fs::exists(planet.getSpawnFieldStoragePath(field_id)));
    EXPECT_EQ(fs::file_size(planet.getSpawnFieldStoragePath(field_id)), field_file_size_before_flush);
    ASSERT_TRUE(fs::exists(scratch_root / "planet_ids.bin"));

    Planet restored_planet(earth_radius, 3, k_test_resolution_power, scratch_root);
    SpawnFieldMetaData restored_field;
    ASSERT_TRUE(restored_planet.loadSpawnField(field_id, restored_field));
    EXPECT_EQ(restored_field.category, "vegetation");
    EXPECT_EQ(restored_field.points.size(), 2);
    EXPECT_EQ(restored_field.spawn_types.front().label, "grass_patch_b");

    SpawnFieldMetaData next_field = field;
    const SpawnFieldId next_id = restored_planet.addSpawnField(0, next_field, {{0, 0}}, indices);
    EXPECT_EQ(next_id, 2U);

    fs::remove_all(scratch_root);
}

TEST(LandscapeGenerationTest, RepeatedMeshLabelInSameCellDoesNotDuplicateExistingMesh) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, 2);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    TerrainCell cell;
    cell.second.emplace_back(MeshMetaData{"tree_large_round_a", 1.0F, 0.0F});

    TerrainCell same_label_cell;
    same_label_cell.second.emplace_back(MeshMetaData{"tree_large_round_a", k_repeated_mesh_size, 0.0F});

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    cells.emplace(std::pair<u32, u32>{0, 0}, std::move(cell));
    std::unordered_map<std::pair<u32, u32>, TerrainCell> same_label_cells;
    same_label_cells.emplace(std::pair<u32, u32>{0, 0}, std::move(same_label_cell));

    std::unordered_set<TerrainTileId> indices;
    landscape->fromTerrainCells(cells, indices);
    indices.clear();
    landscape->fromTerrainCells(same_label_cells, indices);

    const TerrainTile &tile = landscape->loadTile(utils::QuadNodeIndex{2, 0, 0});
    auto mesh_iter = tile.meshes.find(std::pair<u32, u32>{0, 0});
    ASSERT_NE(mesh_iter, tile.meshes.end());
    EXPECT_EQ(mesh_iter->second.size(), 1);
    EXPECT_EQ(mesh_iter->second.front().label, "tree_large_round_a");
}

TEST(LandscapeGenerationTest, MeshCountDoesNotExceedTileLimit) {
    constexpr f64 earth_radius = 6371000.0;
    Planet planet(earth_radius, 3, k_test_resolution_power);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    u32 generated_meshes = 0;
    for (u32 row = 0; row < k_test_resolution; ++row) {
        for (u32 col = 0; col < k_test_resolution; ++col) {
            TerrainCell cell;
            for (u32 label_idx = 0; label_idx < 256; ++label_idx) {
                cell.second.emplace_back(MeshMetaData{"user_mesh_" + std::to_string(generated_meshes), 1.0F, 0.0F});
                ++generated_meshes;
                if (generated_meshes > k_max_meshes_per_tile) {
                    break;
                }
            }
            cells.emplace(std::pair<u32, u32>{row, col}, std::move(cell));
            if (generated_meshes > k_max_meshes_per_tile) {
                break;
            }
        }
        if (generated_meshes > k_max_meshes_per_tile) {
            break;
        }
    }

    std::unordered_set<TerrainTileId> indices;
    landscape->fromTerrainCells(cells, indices);

    const TerrainTile &tile = landscape->loadTile(utils::QuadNodeIndex{2, 0, 0});
    EXPECT_EQ(countMeshes(tile), k_max_meshes_per_tile);
}

TEST(LandscapeGenerationTest, BakeAncestorsAveragesLeafQuadrantIntoParentCell) {
    constexpr f64 earth_radius = 6371000.0;
    // Per-test scratch dir so a `version`-encoded freshness signal left
    // over from a prior test run doesn't make the ensureFresh skip
    // path fire when this test wants a real bake.
    namespace fs = std::filesystem;
    const fs::path scratch_root = fs::temp_directory_path() / "vernon_bake_ancestors_box_filter_test";
    fs::remove_all(scratch_root);
    fs::create_directories(scratch_root);
    // lod_num=3 -> leaf_lod=2. resolution_power=2 -> leaf_res=4. So one
    // leaf is 4x4 cells; the lod-1 parent covers 4 leaves and has
    // resolution 4 >> 1 = 2 cells. Each parent cell aggregates a 4x4
    // block from exactly ONE leaf (one quadrant), under R_c = 2 * R_p.
    Planet planet(earth_radius, 3, 2, scratch_root);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    // Populate 4 sibling leaves under parent (lod=1, u=0, v=0) with
    // different constant heights so we can tell which quadrant fed which
    // parent cell after the bake.
    constexpr std::array<f32, 4> k_leaf_heights{1.0F, 2.0F, 3.0F, 4.0F};
    constexpr u32 k_leaf_res = 4;
    for (u32 child_idx = 0; child_idx < 4; ++child_idx) {
        // Match QuadTree::children ordering exactly:
        //   [0]=(2u, 2v)   [1]=(2u, 2v+1)
        //   [2]=(2u+1, 2v) [3]=(2u+1, 2v+1)
        const u32 quad_u = child_idx / 2;
        const u32 quad_v = child_idx % 2;
        std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
        for (u32 internal_v = 0; internal_v < k_leaf_res; ++internal_v) {
            for (u32 internal_u = 0; internal_u < k_leaf_res; ++internal_u) {
                // fromTerrainCells expects "global" (super-grid) coords
                // where leaf (u,v) occupies cells [u*R, (u+1)*R) along each
                // axis at the leaf resolution.
                const u32 grid_u = (quad_u * k_leaf_res) + internal_u;
                const u32 grid_v = (quad_v * k_leaf_res) + internal_v;
                TerrainCell cell;
                cell.first.emplace_back(
                    TerrainSurfaceCell{k_leaf_heights.at(child_idx), 1.0F, TerrainLayerKind::Grass});
                cells.emplace(std::pair<u32, u32>{grid_u, grid_v}, std::move(cell));
            }
        }
        std::unordered_set<TerrainTileId> indices;
        landscape->fromTerrainCells(cells, indices);
        landscape->inferTouchedTerrainTiles(indices);
    }

    // Ask for the parent (lod=1) explicitly. Leaves at lod=2 should be
    // ignored by bakeAncestors (per design). lod=0 is below the resolution
    // floor (R would be 1) and also a no-op.
    std::vector<utils::QuadNodeIndex> visible{
        utils::QuadNodeIndex{2, 0, 0}, // leaf — ignored
        utils::QuadNodeIndex{1, 0, 0}, // ancestor — should bake
        utils::QuadNodeIndex{0, 0, 0}, // below floor — ignored
    };
    auto baked = landscape->bakeAncestors(visible);
    ASSERT_EQ(baked.size(), 1U);
    EXPECT_EQ(baked.front().lod, 1U);
    EXPECT_EQ(baked.front().u_idx, 0U);
    EXPECT_EQ(baked.front().v_idx, 0U);

    const TerrainTile &parent = landscape->loadTile(utils::QuadNodeIndex{1, 0, 0});
    EXPECT_EQ(parent.height_map.rows(), 2);
    EXPECT_EQ(parent.height_map.cols(), 2);
    // Each parent cell averages a single child's 4x4 block of constant
    // height, so the parent cell value equals the child's constant.
    EXPECT_FLOAT_EQ(parent.height_map(0, 0), k_leaf_heights[0]);
    EXPECT_FLOAT_EQ(parent.height_map(0, 1), k_leaf_heights[1]);
    EXPECT_FLOAT_EQ(parent.height_map(1, 0), k_leaf_heights[2]);
    EXPECT_FLOAT_EQ(parent.height_map(1, 1), k_leaf_heights[3]);

    // Second call with no new leaf data is a no-op: version comparison
    // says all 4 children are unchanged since the prior bake.
    auto rebaked = landscape->bakeAncestors(visible);
    EXPECT_TRUE(rebaked.empty());
    fs::remove_all(scratch_root);
}

TEST(LandscapeGenerationTest, BakeAncestorsTreatsFallbackLeavesAsUnobserved) {
    constexpr f64 earth_radius = 6371000.0;
    namespace fs = std::filesystem;
    const fs::path scratch_root = fs::temp_directory_path() / "vernon_bake_ancestors_fallback_leaf_test";
    fs::remove_all(scratch_root);
    fs::create_directories(scratch_root);
    Planet planet(earth_radius, 3, 2, scratch_root);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    constexpr u32 k_leaf_res = 4;
    constexpr f32 k_height = 7.0F;
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    for (u32 v = 0; v < k_leaf_res; ++v) {
        for (u32 u = 0; u < k_leaf_res; ++u) {
            TerrainCell cell;
            cell.first.emplace_back(TerrainSurfaceCell{k_height, 1.0F, TerrainLayerKind::Grass});
            cells.emplace(std::pair<u32, u32>{u, v}, std::move(cell));
        }
    }
    std::unordered_set<TerrainTileId> indices;
    landscape->fromTerrainCells(cells, indices);
    landscape->inferTouchedTerrainTiles(indices);
    // A leaf nothing observed, as the runtime generates it on a miss: noise heights and zero confidence.
    const TerrainTile &fallback = landscape->loadTile(utils::QuadNodeIndex{2, 0, 1});
    ASSERT_EQ(fallback.confidence.rows(), static_cast<Eigen::Index>(k_leaf_res));
    ASSERT_EQ(fallback.confidence.cols(), static_cast<Eigen::Index>(k_leaf_res));
    ASSERT_EQ(fallback.confidence.maxCoeff(), 0.0F);

    const auto baked = landscape->bakeAncestors({utils::QuadNodeIndex{1, 0, 0}});
    ASSERT_EQ(baked.size(), 1U);
    const TerrainTile &parent = landscape->loadTile(utils::QuadNodeIndex{1, 0, 0});
    EXPECT_FLOAT_EQ(parent.height_map(0, 0), k_height);
    // The fallback's quadrant is filled from the observed one rather than its noise.
    EXPECT_FLOAT_EQ(parent.height_map(0, 1), k_height);
    fs::remove_all(scratch_root);
}

TEST(LandscapeGenerationTest, BakeAncestorsSkipsAncestorWithoutAnyChild) {
    constexpr f64 earth_radius = 6371000.0;
    // Use a per-test scratch dir so any tile files written by sibling
    // tests in this binary (which also bake at lod=1, u=0, v=0) don't
    // false-positive this test's "file should not exist" check.
    namespace fs = std::filesystem;
    const fs::path scratch_root = fs::temp_directory_path() / "vernon_bake_ancestors_no_child_test";
    fs::remove_all(scratch_root);
    fs::create_directories(scratch_root);

    // Same tiny config: leaf=4x4, parent=2x2. We intentionally do NOT
    // populate any leaves, then request the parent. The bake should
    // produce nothing (no useless zero+Dirt placeholder file on disk,
    // no version bump shipped to the client, no LRU pollution).
    Planet planet(earth_radius, 3, 2, scratch_root);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    std::vector<utils::QuadNodeIndex> visible{utils::QuadNodeIndex{1, 0, 0}};
    auto baked = landscape->bakeAncestors(visible);
    EXPECT_TRUE(baked.empty());

    // The parent file must NOT have been written.
    const auto data_path = planet.getStorageFolder(0) / utils::format("lod{}_u{}_v{}.data.bin", 1, 0, 0);
    EXPECT_FALSE(fs::exists(data_path));
    fs::remove_all(scratch_root);
}

TEST(LandscapeGenerationTest, BakeAncestorsPersistsFreshnessAcrossReload) {
    constexpr f64 earth_radius = 6371000.0;
    namespace fs = std::filesystem;
    const fs::path scratch_root = fs::temp_directory_path() / "vernon_bake_ancestors_persist_test";
    fs::remove_all(scratch_root);
    fs::create_directories(scratch_root);

    constexpr u32 k_leaf_res = 4;
    constexpr std::array<f32, 4> k_leaf_heights{1.0F, 2.0F, 3.0F, 4.0F};
    constexpr u32 k_expected_baked = 1U;
    // First Planet instance: populate leaves, bake ancestor, let it
    // flush to disk. The freshness signal goes into ancestor.version
    // (= sum(children.version) + 1) which is part of data.bin, so no
    // sidecar is needed — the tile file itself carries everything
    // the second instance below needs to skip its rebake.
    {
        Planet planet(earth_radius, 3, 2, scratch_root);
        auto *landscape = planet.getLandscape(0);
        ASSERT_NE(landscape, nullptr);
        for (u32 child_idx = 0; child_idx < 4; ++child_idx) {
            const u32 quad_u = child_idx / 2;
            const u32 quad_v = child_idx % 2;
            std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
            for (u32 internal_v = 0; internal_v < k_leaf_res; ++internal_v) {
                for (u32 internal_u = 0; internal_u < k_leaf_res; ++internal_u) {
                    const u32 grid_u = (quad_u * k_leaf_res) + internal_u;
                    const u32 grid_v = (quad_v * k_leaf_res) + internal_v;
                    TerrainCell cell;
                    cell.first.emplace_back(
                        TerrainSurfaceCell{k_leaf_heights.at(child_idx), 1.0F, TerrainLayerKind::Grass});
                    cells.emplace(std::pair<u32, u32>{grid_u, grid_v}, std::move(cell));
                }
            }
            std::unordered_set<TerrainTileId> indices;
            landscape->fromTerrainCells(cells, indices);
            landscape->inferTouchedTerrainTiles(indices);
            landscape->flush({utils::QuadNodeIndex{2, quad_u, quad_v}});
        }
        std::vector<utils::QuadNodeIndex> visible{utils::QuadNodeIndex{1, 0, 0}};
        const auto baked = landscape->bakeAncestors(visible);
        ASSERT_EQ(baked.size(), k_expected_baked);
    }

    // Second Planet instance: cold start (no in-memory state). Same
    // leaves on disk, same visibility request. The reloaded ancestor's
    // `version` already exceeds the children's current sum (it was
    // set to that sum + 1 at the first bake), so the rebake must be
    // skipped — proving the freshness signal survives the restart
    // without any auxiliary sidecar file.
    {
        Planet planet(earth_radius, 3, 2, scratch_root);
        auto *landscape = planet.getLandscape(0);
        ASSERT_NE(landscape, nullptr);

        std::vector<utils::QuadNodeIndex> visible{utils::QuadNodeIndex{1, 0, 0}};
        const auto baked = landscape->bakeAncestors(visible);
        EXPECT_TRUE(baked.empty()) << "expected freshness to survive process restart";
    }

    fs::remove_all(scratch_root);
}

TEST(LandscapeGenerationTest, BakeAncestorsFloodFillsMissingChildQuadrants) {
    constexpr f64 earth_radius = 6371000.0;
    // Per-test scratch dir for the same reason as the box-filter test
    // above — keeps the ensureFresh skip path from triggering on a
    // pre-existing ancestor file with a high `version`.
    namespace fs = std::filesystem;
    const fs::path scratch_root = fs::temp_directory_path() / "vernon_bake_ancestors_flood_fill_test";
    fs::remove_all(scratch_root);
    fs::create_directories(scratch_root);
    // Same shape as the prior test: leaf=4x4 cells, parent=2x2 cells.
    // We populate ONLY ONE leaf (quadrant 0 = top-left) and leave the
    // other 3 quadrants completely unobserved. The bake should produce a
    // parent whose top-left cell averages the observed leaf, and whose
    // other three cells are flood-filled to the same height/layer instead
    // of being left at zero (which would otherwise create a hard step at
    // the quadrant border).
    Planet planet(earth_radius, 3, 2, scratch_root);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    constexpr f32 k_only_observed_height = 17.0F;
    constexpr u32 k_leaf_res = 4;
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    for (u32 internal_v = 0; internal_v < k_leaf_res; ++internal_v) {
        for (u32 internal_u = 0; internal_u < k_leaf_res; ++internal_u) {
            TerrainCell cell;
            cell.first.emplace_back(TerrainSurfaceCell{k_only_observed_height, 1.0F, TerrainLayerKind::Grass});
            cells.emplace(std::pair<u32, u32>{internal_u, internal_v}, std::move(cell));
        }
    }
    std::unordered_set<TerrainTileId> indices;
    landscape->fromTerrainCells(cells, indices);
    landscape->inferTouchedTerrainTiles(indices);

    std::vector<utils::QuadNodeIndex> visible{utils::QuadNodeIndex{1, 0, 0}};
    auto baked = landscape->bakeAncestors(visible);
    ASSERT_EQ(baked.size(), 1U);

    const TerrainTile &parent = landscape->loadTile(utils::QuadNodeIndex{1, 0, 0});
    ASSERT_EQ(parent.height_map.rows(), 2);
    ASSERT_EQ(parent.height_map.cols(), 2);
    // The directly-baked cell (top-left quadrant of parent, fed by leaf
    // (0,0)) gets the observed height by averaging the leaf's 4x4 block.
    EXPECT_FLOAT_EQ(parent.height_map(0, 0), k_only_observed_height);
    // The other three cells came from missing children, so they were
    // stamped with zero+Dirt then flood-filled from the only neighbor
    // that has confidence > 0: cell (0,0). After the BFS they should all
    // carry the same height AND propagate the Grass layer instead of
    // staying on the Dirt default.
    EXPECT_FLOAT_EQ(parent.height_map(0, 1), k_only_observed_height);
    EXPECT_FLOAT_EQ(parent.height_map(1, 0), k_only_observed_height);
    EXPECT_FLOAT_EQ(parent.height_map(1, 1), k_only_observed_height);
    for (u32 par_v = 0; par_v < 2; ++par_v) {
        for (u32 par_u = 0; par_u < 2; ++par_u) {
            const u32 col = (par_v * 2) + par_u;
            EXPECT_EQ(parent.layer_weight(static_cast<u32>(TerrainLayerKind::Grass), col), 255)
                << "expected Grass layer to flood-fill at (" << par_u << "," << par_v << ")";
            EXPECT_EQ(parent.layer_weight(static_cast<u32>(TerrainLayerKind::Dirt), col), 0)
                << "expected Dirt default cleared at (" << par_u << "," << par_v << ")";
        }
    }
    fs::remove_all(scratch_root);
}

TEST(LandscapeGenerationTest, BakeAncestorsAggregatesChildMeshesAtGlobalKeys) {
    constexpr f64 earth_radius = 6371000.0;
    namespace fs = std::filesystem;
    const fs::path scratch_root = fs::temp_directory_path() / "vernon_bake_ancestors_mesh_aggregate_test";
    fs::remove_all(scratch_root);
    fs::create_directories(scratch_root);

    // Same tiny config as the other bake tests: lod_num=3, res_pow=2
    // → leaf_lod=2, leaf_res=4, max_lod=4. So a global cell key has
    // values in [0, 16) per axis. Each of the 4 sibling leaves under
    // lod-1 (0,0) gets k_meshes_per_leaf meshes — chosen high enough
    // that 4 × k_meshes_per_leaf > k_max_meshes_per_terrain_tile (15)
    // so the aggregated parent provably exceeds the per-leaf cap. If
    // the cap were (incorrectly) re-applied at the ancestor we'd see
    // a truncated count here.
    constexpr u32 k_meshes_per_leaf = 8;
    constexpr u32 k_expected_parent_meshes = 4 * k_meshes_per_leaf;
    // static_assert(k_expected_parent_meshes > k_max_meshes_per_terrain_tile,
    //               "test must exceed the per-leaf cap to prove ancestor isn't capped");
    Planet planet(earth_radius, 3, 2, scratch_root);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    // Place k_meshes_per_leaf meshes at distinct global cells inside
    // each leaf's coverage area. Leaf (quad_u, quad_v) covers global
    // u in [quad_u*4, quad_u*4+4) and similarly for v. Lambda needs
    // explicit capture of k_meshes_per_leaf — MSVC won't ODR-implicitly
    // pick up the constexpr from the enclosing scope.
    auto leaf_local_keys = [k_meshes_per_leaf](u32 quad_u, u32 quad_v) {
        std::vector<std::pair<u32, u32>> keys;
        for (u32 local_u = 0; local_u < 4; ++local_u) {
            for (u32 local_v = 0; local_v < 4; ++local_v) {
                if (keys.size() >= k_meshes_per_leaf) {
                    break;
                }
                keys.emplace_back((quad_u * 4) + local_u, (quad_v * 4) + local_v);
            }
            if (keys.size() >= k_meshes_per_leaf) {
                break;
            }
        }
        return keys;
    };

    for (u32 child_idx = 0; child_idx < 4; ++child_idx) {
        const u32 quad_u = child_idx / 2;
        const u32 quad_v = child_idx % 2;
        const auto keys = leaf_local_keys(quad_u, quad_v);
        std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
        for (u32 mesh_idx = 0; mesh_idx < keys.size(); ++mesh_idx) {
            TerrainCell cell;
            cell.first.emplace_back(TerrainSurfaceCell{static_cast<f32>(1 + child_idx), 1.0F, TerrainLayerKind::Grass});
            // Use a different label per mesh so the leaf's own
            // appendUniqueMeshes keeps all of them.
            cell.second.emplace_back(MeshMetaData{
                "ancestor_mesh_" + std::to_string(child_idx) + "_" + std::to_string(mesh_idx), 1.0F, 0.0F});
            cells.emplace(keys.at(mesh_idx), std::move(cell));
        }
        std::unordered_set<TerrainTileId> indices;
        landscape->fromTerrainCells(cells, indices);
        landscape->inferTouchedTerrainTiles(indices);
    }

    // Sanity: each leaf stores its meshes under the GLOBAL keys it came
    // in with (not tile-internal modulos).
    for (u32 child_idx = 0; child_idx < 4; ++child_idx) {
        const u32 quad_u = child_idx / 2;
        const u32 quad_v = child_idx % 2;
        const auto leaf_index = utils::QuadNodeIndex{2, quad_u, quad_v};
        const TerrainTile &leaf = landscape->loadTile(leaf_index);
        EXPECT_EQ(leaf.meshes.size(), k_meshes_per_leaf) << "leaf " << child_idx << " mesh count off";
    }

    const std::vector<utils::QuadNodeIndex> visible{utils::QuadNodeIndex{1, 0, 0}};
    const auto baked = landscape->bakeAncestors(visible);
    ASSERT_EQ(baked.size(), 1U);

    // The parent must contain ALL four leaves' meshes. Size alone is
    // a sufficient assertion here:
    //   - k_expected_parent_meshes (32) > k_max_meshes_per_terrain_tile
    //     (15), so any erroneous re-application of the leaf cap on the
    //     ancestor would cut the size to <= 15.
    //   - Each global key the test inserts is unique across leaves
    //     (leaves cover disjoint global-cell rectangles), so size ==
    //     expected count implies every key landed exactly once.
    const TerrainTile &parent = landscape->loadTile(utils::QuadNodeIndex{1, 0, 0});
    EXPECT_EQ(parent.meshes.size(), k_expected_parent_meshes)
        << "ancestor should aggregate every child mesh; leaf cap " << k_max_meshes_per_terrain_tile
        << " must NOT apply here";
    fs::remove_all(scratch_root);
}

TEST(LandscapeGenerationTest, BakeAncestorsRealisticVisibleSetBenchmark) {
    // Benchmark the production config (lod_num=17, resolution_power=8)
    // against the user-supplied realistic visibility shape
    // [13:1, 14:3, 15:0, 16:4]. lod-13 covers the same area as the
    // lod-14 tiles (spatially overlapping), so its recursion bakes
    // every chain ancestor; the explicit lod-14 entries then short-
    // circuit on the `visited` set, and the 4 lod-16 entries are
    // skipped by ensureFresh (leaves are refreshed by commit(), not
    // by bakeAncestors). Total expected bakes: 16 lod-15 + 4 lod-14
    // + 1 lod-13 = 21 ancestor tiles for the cold-start run.
    //
    // Prints two numbers:
    //   - cold start: every chain ancestor stale, ~64 leaves loaded
    //     under LRU pressure (capacity 36 < 64), all 21 ancestor
    //     files written to disk.
    //   - steady state: same call again, nothing has changed.
    //     `current_sum == ancestor.version` skip-path fires for
    //     every ancestor and pays zero write I/O.

    constexpr f64 earth_radius = 6371000.0;
    namespace fs = std::filesystem;
    const fs::path scratch_root = fs::temp_directory_path() / "vernon_bake_ancestors_realistic_bench";
    fs::remove_all(scratch_root);
    fs::create_directories(scratch_root);

    constexpr u32 k_lod_num = 17;
    constexpr u32 k_res_pow = 8;
    constexpr u32 k_leaf_res = 1U << k_res_pow;
    constexpr u32 k_leaves_per_lod13_side = 8U; // 4^(16-13) = 64 total leaves
    constexpr u32 k_expected_baked = 21U;       // 16 lod-15 + 4 lod-14 + 1 lod-13

    Planet planet(earth_radius, k_lod_num, k_res_pow, scratch_root);
    auto *landscape = planet.getLandscape(0);
    ASSERT_NE(landscape, nullptr);

    // visible_set [13:1, 14:3, 15:0, 16:4] — spatially nested so all
    // 3 lod-14 entries are descendants of the lod-13 one, and the 4
    // lod-16 entries sit under one of the lod-14 areas.
    const std::vector<utils::QuadNodeIndex> visible{
        utils::QuadNodeIndex{13, 0, 0}, utils::QuadNodeIndex{14, 0, 0}, utils::QuadNodeIndex{14, 0, 1},
        utils::QuadNodeIndex{14, 1, 0}, utils::QuadNodeIndex{16, 0, 0}, utils::QuadNodeIndex{16, 0, 1},
        utils::QuadNodeIndex{16, 1, 0}, utils::QuadNodeIndex{16, 1, 1},
    };

    // Populate one observed cell per leaf for the 64 leaves under
    // lod-13 (0, 0). One cell is enough to trigger leaf.version=1 and
    // make the bake produce real data (inferTouchedTerrainTiles
    // flood-fills the rest of the leaf from that single seed). Also
    // attach one mesh per leaf so the bake's mesh aggregation
    // path is exercised on every ancestor (otherwise the merge loop
    // would no-op and we'd be measuring an unrealistic best case).
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    for (u32 leaf_u = 0; leaf_u < k_leaves_per_lod13_side; ++leaf_u) {
        for (u32 leaf_v = 0; leaf_v < k_leaves_per_lod13_side; ++leaf_v) {
            const u32 grid_u = (leaf_u * k_leaf_res) + (k_leaf_res / 2);
            const u32 grid_v = (leaf_v * k_leaf_res) + (k_leaf_res / 2);
            TerrainCell cell;
            cell.first.emplace_back(TerrainSurfaceCell{10.0F, 1.0F, TerrainLayerKind::Grass});
            cell.second.emplace_back(MeshMetaData{"building", 1.0F, 0.0F});
            cells.emplace(std::pair<u32, u32>{grid_u, grid_v}, std::move(cell));
        }
    }
    std::unordered_set<TerrainTileId> indices;
    landscape->fromTerrainCells(cells, indices);
    landscape->inferTouchedTerrainTiles(indices);
    // NOTE: don't call landscape->flush(all 64 leaves) here. With 64
    // leaves and LRU capacity 36, ~28 have already been evicted to
    // disk by the populate path itself (eviction calls
    // writeTileToStorage). For the still-in-memory leaves the bake
    // can read them directly; for the evicted ones loadTileFromStorage
    // brings them back. Explicitly flushing an evicted index would
    // hit `quad_tree_.getNodeData` which default-constructs an empty
    // entry on miss and would clobber the real on-disk data — that's
    // a known foot-gun in the existing Landscape::flush API that
    // happens not to bite in production (touched leaves per frame
    // stay well under capacity).

    using clk = std::chrono::steady_clock;

    // Cold-start bake: every chain ancestor needs to be built, and
    // most leaves were evicted to disk during the populate phase
    // (LRU capacity 36 < 64 leaves), so this also measures the
    // worst-case disk-load + box-filter + write cost.
    const auto cold_t0 = clk::now();
    const auto baked = landscape->bakeAncestors(visible);
    const auto cold_t1 = clk::now();
    const auto cold_us = std::chrono::duration_cast<std::chrono::microseconds>(cold_t1 - cold_t0).count();

    // Steady-state: nothing in the input changed, so every ancestor's
    // `version` already equals current_sum(children.version) and
    // ensureFresh returns immediately for all of them.
    const auto steady_t0 = clk::now();
    const auto rebaked = landscape->bakeAncestors(visible);
    const auto steady_t1 = clk::now();
    const auto steady_us = std::chrono::duration_cast<std::chrono::microseconds>(steady_t1 - steady_t0).count();

    std::cout << "[BENCHMARK] visible_set [13:1, 14:3, 15:0, 16:4]\n"
              << "  config:         lod_num=" << k_lod_num << ", res_pow=" << k_res_pow << " (leaf_res=" << k_leaf_res
              << ")\n"
              << "  baked count:    " << baked.size() << " ancestors\n"
              << "  cold start:     " << cold_us << " us (" << (static_cast<double>(cold_us) / 1000.0) << " ms)\n"
              << "  steady state:   " << steady_us << " us (" << (static_cast<double>(steady_us) / 1000.0) << " ms)\n"
              << "  rebaked count:  " << rebaked.size() << " (expected 0)\n";

    EXPECT_EQ(baked.size(), k_expected_baked);
    EXPECT_TRUE(rebaked.empty());
    fs::remove_all(scratch_root);
}

// Splits writeTileToStorage's cost into (a) serialize-to-buffer (CPU: the
// element-by-element BinarySerializer over a leaf tile's ~458k values) and
// (b) the actual disk write (bulk ofstream of the blob + tmp->final rename,
// matching writeTileToStorage). Tells us which half to optimize.
TEST(LandscapeGenerationTest, SerializeVsDiskWriteBenchmark) {
    using clk = std::chrono::steady_clock;
    namespace fs = std::filesystem;
    constexpr u32 res = 256; // production leaf resolution (1 << res_pow=8)
    constexpr int iters = 50;

    TerrainTile tile;
    tile.version = 1;
    tile.height_map = Eigen::MatrixXf::Random(res, res);
    tile.confidence = Eigen::MatrixXf::Random(res, res);
    tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, res * res);
    tile.layer_weight.row(static_cast<u8>(TerrainLayerKind::Dirt)).setConstant(255);

    // (a) serialize-to-buffer only, no disk. data.bin = version + height_map +
    // layer_weight + meshes; conf.bin = confidence (mirrors the two writes).
    std::string data_blob;
    std::string conf_blob;
    const auto s0 = clk::now();
    for (int i = 0; i < iters; ++i) {
        BinarySerializer bs;
        bs << tile;
        data_blob = bs.str();
        BinarySerializer cs;
        cs << tile.confidence;
        conf_blob = cs.str();
    }
    const auto s1 = clk::now();
    const double serialize_ms =
        static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(s1 - s0).count()) / 1000.0 / iters;

    // (b) disk-write only: bulk-write the prebuilt blobs, tmp+rename like
    // writeTileToStorage. No fsync (the bake doesn't fsync either).
    auto dir = fs::temp_directory_path() / "vernon_ser_bench";
    fs::create_directories(dir);
    // Distinct file per iteration so this includes fresh-file creation +
    // (on Windows) Defender's on-write scan — costs the per-tile bake pays.
    const auto w0 = clk::now();
    for (int i = 0; i < iters; ++i) {
        auto data_path = dir / utils::format("tile{}.data.bin", i);
        auto tmp_path = data_path;
        tmp_path += ".tmp";
        {
            std::ofstream f(tmp_path.string(), std::ios::binary);
            f.write(data_blob.data(), static_cast<std::streamsize>(data_blob.size()));
        }
        {
            std::ofstream f((dir / utils::format("tile{}.conf.bin", i)).string(), std::ios::binary);
            f.write(conf_blob.data(), static_cast<std::streamsize>(conf_blob.size()));
        }
        std::error_code ec;
        fs::rename(tmp_path, data_path, ec);
    }
    const auto w1 = clk::now();
    const double disk_ms =
        static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(w1 - w0).count()) / 1000.0 / iters;

    std::cout << "[SER-BENCH] leaf res=" << res << " iters=" << iters << "\n"
              << "  data_blob=" << data_blob.size() << " B  conf_blob=" << conf_blob.size() << " B\n"
              << "  serialize-to-buffer:  " << serialize_ms << " ms/tile\n"
              << "  disk-write (tmp+rename, 2 files): " << disk_ms << " ms/tile\n";
    fs::remove_all(dir);
    SUCCEED();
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

TEST(LandscapeTest, ATileNeverBakedIsFlat) {
    const std::filesystem::path storage = std::filesystem::temp_directory_path() / "vernon_landscape_flat_test";
    std::filesystem::remove_all(storage);
    const Landscape landscape(1000.0, 4, k_test_resolution_power, storage);
    for (const utils::QuadNodeIndex &index : {utils::QuadNodeIndex{3, 5, 2}, utils::QuadNodeIndex{1, 1, 0}}) {
        const TerrainTile &tile = landscape.loadTile(index);
        const u32 resolution = k_test_resolution >> (3 - index.lod);
        ASSERT_EQ(tile.height_map.rows(), resolution);
        EXPECT_TRUE(tile.height_map.isZero());
    }
    EXPECT_EQ(landscape.sampleHeight(-120.0, 470.0), 0.0);
}

TEST(LandscapeTest, AHeightIsSampledFromTheLeafTileUnderThePointAsItsPatchDrawsIt) {
    const std::filesystem::path storage = std::filesystem::temp_directory_path() / "vernon_landscape_sample_test";
    std::filesystem::remove_all(storage);
    Landscape landscape(800.0, 3, k_test_resolution_power, storage);
    // Leaves are 200 m; leaf (1, 2) covers x in [-200, 0] and y in [0, 200], and its cells rise along u.
    Eigen::MatrixXf heights(k_test_resolution, k_test_resolution);
    for (u32 u = 0; u < k_test_resolution; ++u) {
        heights.row(u).setConstant(static_cast<f32>(u) * 10.0F);
    }
    landscape.getLandscape()->addTile(2, 1, 2, heights);
    EXPECT_FLOAT_EQ(landscape.sampleHeight(-100.0, 100.0), sampleTileHeight(heights, 0.5, 0.5));
    EXPECT_FLOAT_EQ(landscape.sampleHeight(-175.0, 30.0), 0.0F) << "below the first cell's center it clamps";
    EXPECT_EQ(landscape.sampleHeight(100.0, 100.0), 0.0) << "a neighbour never baked is flat";
}

TEST(LandscapeTest, APointMapsToTheCellUnderItClampedToTheSquare) {
    const std::filesystem::path storage = std::filesystem::temp_directory_path() / "vernon_landscape_cell_test";
    std::filesystem::remove_all(storage);
    const Landscape landscape(800.0, 3, k_test_resolution_power, storage);
    // Lod 2 cells are 200 m, from x = -400.
    EXPECT_EQ(landscape.mapToCell(-399.0, 399.0, 2), (std::pair<u32, u32>{0, 3}));
    EXPECT_EQ(landscape.mapToCell(0.0, -0.5, 2), (std::pair<u32, u32>{2, 1}));
    EXPECT_EQ(landscape.mapToCell(-900.0, 400.0, 2), (std::pair<u32, u32>{0, 3})) << "beyond the square it clamps";
}

TEST(LandscapeTest, SpawnFieldsAreStoredOnceAndListedOnTheLeavesTheyTouchAcrossSessions) {
    namespace fs = std::filesystem;
    const fs::path storage = fs::temp_directory_path() / "vernon_landscape_spawn_field_test";
    fs::remove_all(storage);
    SpawnFieldMetaData field{0, "vegetation", "park", {SpawnFieldPoint{0, 0, 0}}, 3.5F, 7U, {}, 1.0F, 4, 0.5F};
    SpawnFieldId field_id = 0;
    {
        Landscape landscape(800.0, 3, k_test_resolution_power, storage);
        std::unordered_set<TerrainTileId> indices;
        field_id = landscape.addSpawnField(field, {{0, 0}, {k_test_resolution, 1}}, indices);
        EXPECT_EQ(field_id, 1U);
        EXPECT_EQ(indices.size(), 2U) << "its cells lie on leaves (0, 0) and (1, 0)";
        for (const utils::QuadNodeIndex &leaf : {utils::QuadNodeIndex{2, 0, 0}, utils::QuadNodeIndex{2, 1, 0}}) {
            EXPECT_TRUE(landscape.loadTile(leaf).field_ids.count(field_id) == 1);
        }
        std::vector<utils::QuadNodeIndex> changed;
        for (const TerrainTileId id : indices) {
            changed.emplace_back(landscape.getTileIndex(id));
        }
        landscape.flush(changed);
    }
    Landscape restored(800.0, 3, k_test_resolution_power, storage);
    const Option<SpawnFieldMetaData> stored = restored.loadSpawnField(field_id);
    ASSERT_TRUE(stored.has_value());
    EXPECT_EQ(stored->region_kind, "park");
    EXPECT_TRUE(restored.loadTile(utils::QuadNodeIndex{2, 1, 0}).field_ids.count(field_id) == 1);
    EXPECT_FALSE(restored.loadSpawnField(field_id + 1).has_value());
    std::unordered_set<TerrainTileId> indices;
    EXPECT_EQ(restored.addSpawnField(field, {{0, 0}}, indices), 2U) << "ids keep counting after a restart";
    fs::remove_all(storage);
}

TEST(LandscapeTest, AssignedTileDataIsWrittenAndReloaded) {
    namespace fs = std::filesystem;
    const fs::path storage = fs::temp_directory_path() / "vernon_landscape_tile_data_test";
    fs::remove_all(storage);
    const utils::QuadNodeIndex leaf{2, 3, 1};
    Eigen::MatrixX<u8> weights = Eigen::MatrixX<u8>::Zero(terrain_layer_num, k_test_resolution * k_test_resolution);
    weights.row(static_cast<u32>(TerrainLayerKind::Grass)).setConstant(k_dense_tile_grass_weight);
    const Eigen::MatrixXf heights = Eigen::MatrixXf::Constant(k_test_resolution, k_test_resolution, 3.0F);
    {
        Landscape landscape(800.0, 3, k_test_resolution_power, storage);
        std::unordered_set<TerrainTileId> indices;
        landscape.assignTileData(leaf, weights, heights, {}, indices);
        ASSERT_EQ(indices.size(), 1U);
        landscape.flush({leaf});
    }
    ASSERT_TRUE(fs::exists(storage / "surface0" / "lod2_u3_v1.data.bin"));
    const Landscape restored(800.0, 3, k_test_resolution_power, storage);
    const TerrainTile &tile = restored.loadTile(leaf);
    EXPECT_EQ(tile.layer_weight(static_cast<u32>(TerrainLayerKind::Grass), 0), k_dense_tile_grass_weight);
    EXPECT_TRUE(tile.height_map.isApproxToConstant(3.0F));
    fs::remove_all(storage);
}

TEST(LandscapeTest, ATileEvictedUnchangedIsRewrittenWithTheSameBytes) {
    namespace fs = std::filesystem;
    const fs::path storage = fs::temp_directory_path() / "vernon_landscape_evict_test";
    fs::remove_all(storage);
    // 256 leaves at lod 4, more than the cache holds, so a sweep over them all evicts and writes every one. Leaves of
    // 32^2 cells hold enough entries for hash order to differ from insertion order.
    constexpr u32 resolution_power = 5;
    constexpr u32 resolution = 1U << resolution_power;
    Landscape landscape(800.0, 5, resolution_power, storage);
    const auto sweep = [&landscape] {
        for (u32 u = 0; u < 16; ++u) {
            for (u32 v = 0; v < 16; ++v) {
                landscape.loadTile(utils::QuadNodeIndex{4, u, v});
            }
        }
    };
    // Meshes on every cell of leaf (3, 1), whose cell map then holds them in hash order.
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    for (u32 u = 0; u < resolution; ++u) {
        for (u32 v = 0; v < resolution; ++v) {
            MeshMetaData mesh;
            mesh.label = "rock_" + std::to_string(u) + "_" + std::to_string(v);
            mesh.size_scale = 1.0F;
            cells[{(3 * resolution) + u, resolution + v}].second.push_back(mesh);
        }
    }
    std::unordered_set<TerrainTileId> indices;
    landscape.getLandscape()->fromTerrainCells(cells, indices);
    const utils::QuadNodeIndex leaf{4, 3, 1};
    landscape.flush({leaf});
    const auto bytes = [&storage] {
        std::ifstream file(storage / "surface0" / "lod4_u3_v1.data.bin", std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(file), {});
    };
    const std::string written = bytes();
    ASSERT_FALSE(written.empty());

    // Read back into a new cell map, then evicted unchanged: its write must reproduce the file.
    sweep();
    EXPECT_EQ(landscape.loadTile(leaf).meshes.size(), resolution * resolution);
    sweep();
    EXPECT_EQ(bytes(), written);
    fs::remove_all(storage);
}

TEST(LandscapeTest, ACameraAboveTheSquareSelectsTilesAroundIt) {
    const std::filesystem::path storage = std::filesystem::temp_directory_path() / "vernon_landscape_select_test";
    std::filesystem::remove_all(storage);
    const Landscape landscape(4000.0, 6, k_test_resolution_power, storage);
    TerrainCamera camera;
    camera.anchor_from_camera =
        utils::RigidTransform<f64, 3>::from({}, Eigen::Vector3d(500.0, -300.0, 600.0)).expect("a finite pose");
    std::vector<TerrainTileId> tiles;
    landscape.regionSelection(calculateTerrainCameraParam(camera, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()),
                              tiles);
    ASSERT_FALSE(tiles.empty()) << "a camera looking down sees the ground";
    const f64 side = landscape.getTileSize(landscape.lodNum() - 1);
    for (const TerrainTileId id : tiles) {
        const utils::QuadNodeIndex index = landscape.getTileIndex(id);
        const f64 tile_side = landscape.getTileSize(index.lod);
        const Eigen::Vector2d center((-2000.0 + ((index.u_idx + 0.5) * tile_side)),
                                     (-2000.0 + ((index.v_idx + 0.5) * tile_side)));
        EXPECT_LT((center - Eigen::Vector2d(500.0, -300.0)).norm(), 1000.0 + side) << "tiles are selected near it";
    }
}
