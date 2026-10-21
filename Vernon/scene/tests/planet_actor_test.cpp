#include "scene/planet_actor.h"
#include "scene/scene.h"
#include "tests/common.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <unordered_map>
#include <unordered_set>

namespace vernon {
namespace {

/// A planet 1 km in radius whose leaves are 4x4 cells: lod 3 leaves, two levels of cells below them.
class PlanetActorTest : public AppTestEnvironment {
protected:
    static constexpr f64 radius = 1000.0;
    static constexpr u32 lods = 4;
    static constexpr u32 resolution_power = 2;
    static constexpr u32 resolution = 1U << resolution_power;
    static constexpr u32 fid = 2;
    static constexpr utils::QuadNodeIndex leaf{lods - 1, 2, 5};

    void SetUp() override {
        storage_ =
            std::filesystem::temp_directory_path() /
            ("vernon_planet_actor_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(storage_);
        planet_ = std::make_unique<Planet>(radius, lods, resolution_power, storage_);
    }

    void TearDown() override {
        planet_.reset();
        std::filesystem::remove_all(storage_);
    }

    /// Gives leaf `index` the heights `height(u, v)` of its cells and distinct weights per layer and cell.
    template <typename Height> void author(const utils::QuadNodeIndex &index, Height height) {
        Eigen::MatrixXf heights(resolution, resolution);
        Eigen::MatrixX<u8> weights(terrain_layer_num, resolution * resolution);
        for (u32 v = 0; v < resolution; ++v) {
            for (u32 u = 0; u < resolution; ++u) {
                heights(u, v) = height(u, v);
                for (u32 layer = 0; layer < terrain_layer_num; ++layer) {
                    weights(layer, (v * resolution) + u) = static_cast<u8>((layer * 40) + (v * resolution) + u);
                }
            }
        }
        std::unordered_map<u32, std::unordered_set<TerrainTileId>> touched;
        planet_->assignTileData(fid, index, weights, heights, touched);
        planet_->getLandscape(fid)->inferTouchedTerrainTiles(touched[fid]);
    }

    /// Planet point `ecef` in the anchor's east-north-up frame.
    static Eigen::Vector3d anchored(const GlobalPosition &anchor, const Eigen::Vector3d &ecef) {
        const Eigen::Vector3d anchor_ecef = anchor.gpsToUnit() * (anchor.altitude + radius);
        return anchor.getENUBasis().transpose() * (ecef - anchor_ecef);
    }

    /// The point `height` above the sphere at face point (a, b).
    Eigen::Vector3d surface(f64 a, f64 b, f64 height) const {
        return planet_->cubeFaceToXYZ<f64>(fid, a, b).normalized() * (radius + height);
    }

    static const TerrainComponent *terrainOf(const Object *object) {
        const TerrainComponent *found = nullptr;
        object->geometries().visitOf<TerrainComponent>([&](const TerrainComponent *component) { found = component; });
        return found;
    }

    std::filesystem::path storage_;
    std::unique_ptr<Planet> planet_;
    Scene scene_;
    const GlobalPosition anchor_{10.0, 20.0, 3.0};
};

TEST_F(PlanetActorTest, TilePatchesSampleTheCellsAtTheirVerticesAndCoverTheTile) {
    author(leaf, [](u32 u, u32 v) { return static_cast<f32>(u + (10 * v)); });
    const TerrainTile &tile = planet_->loadTile(fid, leaf);
    auto made = terrainTilePatch(*planet_, fid, leaf, tile);
    ASSERT_TRUE(made) << made.unwrap_err();
    const render::TerrainPatch &patch = made.unwrap();
    ASSERT_TRUE(render::validateTerrainPatch(patch));
    ASSERT_EQ(patch.resolution, resolution);

    // A vertex takes the mean of the cells around it, the nearest edge cells past the border.
    const auto cell = [](f64 vertex) { return std::clamp(vertex - 0.5, 0.0, static_cast<f64>(resolution - 1)); };
    for (u32 row = 0; row <= resolution; ++row) {
        for (u32 column = 0; column <= resolution; ++column) {
            EXPECT_FLOAT_EQ(patch.heights[(row * (resolution + 1)) + column], cell(column) + (10.0 * cell(row)))
                << column << "," << row;
        }
    }
    for (u32 index = 0; index < resolution * resolution; ++index) {
        const std::array<u8, 4> expected{tile.layer_weight(1, index), tile.layer_weight(2, index),
                                         tile.layer_weight(3, index), tile.layer_weight(4, index)};
        EXPECT_EQ(patch.layer_weights[index], expected) << index;
    }
    EXPECT_FLOAT_EQ(patch.skirt_depth, 33.0F);

    // The grid corners are the tile's corners on the planet.
    const f64 tiles = 1U << leaf.lod;
    for (const auto &[column, row] : {std::pair{0U, 0U}, std::pair{resolution, resolution}}) {
        const f64 a = (((leaf.u_idx + (column / static_cast<f64>(resolution))) / tiles) * 2.0) - 1.0;
        const f64 b = (((leaf.v_idx + (row / static_cast<f64>(resolution))) / tiles) * 2.0) - 1.0;
        const f32 height = patch.heights[(row * (resolution + 1)) + column];
        const Eigen::Vector3d point =
            render::terrainPatchOrigin(patch) + render::terrainPatchPoint(patch, column, row, height);
        EXPECT_LT((point - surface(a, b, height)).norm(), 1.0e-9) << column << "," << row;
    }
}

TEST_F(PlanetActorTest, TilesStandWhereThePlanetPutsThemAroundTheAnchor) {
    author(leaf, [](u32 u, u32 v) { return static_cast<f32>(u + v); });
    PlanetActor actor(planet_.get(), &scene_, nullptr);
    actor.setTileSelectionOverride({{fid, leaf}});
    const f64 tiles = 1U << leaf.lod;
    const f64 a = ((leaf.u_idx / tiles) * 2.0) - 1.0;
    const f64 b = ((leaf.v_idx / tiles) * 2.0) - 1.0;

    u64 revision = 0;
    for (const GlobalPosition &anchor : {anchor_, GlobalPosition{11.0, 19.0, 0.0}}) {
        ASSERT_TRUE(actor.update(anchor));
        const Object *object = actor.tileObject(fid, leaf).expect("the selected tile is drawn");
        const TerrainComponent *terrain = terrainOf(object);
        ASSERT_NE(terrain, nullptr);
        if (revision == 0) {
            revision = terrain->mesh().row().unwrap().get().revision;
        }
        EXPECT_EQ(terrain->mesh().row().unwrap().get().revision, revision) << "moving the anchor rebuilds no patch";
        const render::TerrainPatch &patch = *terrain->patch();
        const Eigen::Vector3f local = render::terrainPatchPoint(patch, 0.0, 0.0, patch.heights.front()).cast<f32>();
        const Eigen::Vector4f world = terrain->worldTransform() * local.homogeneous();
        const Eigen::Vector3d expected = anchored(anchor, surface(a, b, patch.heights.front()));
        EXPECT_LT((world.head<3>().cast<f64>() - expected).norm(), 1.0e-3) << world.transpose();
    }
}

TEST_F(PlanetActorTest, SelectionChangesAddAndRemoveOnlyTheTilesThatChanged) {
    const utils::QuadNodeIndex left{leaf.lod, leaf.u_idx - 1, leaf.v_idx};
    const utils::QuadNodeIndex right{leaf.lod, leaf.u_idx + 1, leaf.v_idx};
    {
        PlanetActor actor(planet_.get(), &scene_, nullptr);
        actor.setTileSelectionOverride({{fid, left}, {fid, leaf}});
        ASSERT_TRUE(actor.update(anchor_));
        EXPECT_EQ(scene_.getObjects().size(), 2U);
        const Object *kept = actor.tileObject(fid, leaf).expect("the selected tile is drawn");
        const u64 revision = terrainOf(kept)->mesh().row().unwrap().get().revision;

        actor.setTileSelectionOverride({{fid, leaf}, {fid, right}});
        ASSERT_TRUE(actor.update(anchor_));
        EXPECT_EQ(actor.tileCount(), 2U);
        EXPECT_EQ(scene_.getObjects().size(), 2U);
        EXPECT_FALSE(actor.tileObject(fid, left));
        EXPECT_TRUE(actor.tileObject(fid, right));
        EXPECT_EQ(actor.tileObject(fid, leaf).expect("still selected"), kept);
        EXPECT_EQ(terrainOf(kept)->mesh().row().unwrap().get().revision, revision);
    }
    EXPECT_TRUE(scene_.getObjects().empty());
}

TEST_F(PlanetActorTest, ChangedTilesAreRebuiltWithTheirSitesStandingOnThem) {
    // The leaf's cells are 4 of the finest cells apart, so its cell (1, 1) holds finest cell (9, 21).
    const std::pair<u32, u32> site_cell{(leaf.u_idx * resolution) + 1, (leaf.v_idx * resolution) + 1};
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    MeshMetaData rock;
    rock.label = "rock_small_a";
    rock.size_scale = 1.0F;
    rock.yaw = 0.0F;
    cells[site_cell].second.push_back(rock);
    std::unordered_set<TerrainTileId> touched;
    planet_->getLandscape(fid)->fromTerrainCells(cells, touched);
    author(leaf, [](u32, u32) { return 0.0F; });

    PlanetActor actor(planet_.get(), &scene_, nullptr);
    actor.setTileSelectionOverride({{fid, leaf}});
    const f64 finest = 1U << (leaf.lod + resolution_power);
    const f64 a = (((site_cell.first + 0.5) / finest) * 2.0) - 1.0;
    const f64 b = (((site_cell.second + 0.5) / finest) * 2.0) - 1.0;
    for (const f32 height : {0.0F, 2.0F}) {
        if (height != 0.0F) {
            author(leaf, [height](u32, u32) { return height; });
        }
        ASSERT_TRUE(actor.update(anchor_));
        const std::vector<Object *> sites = actor.siteObjects(fid, leaf);
        ASSERT_EQ(sites.size(), 1U);
        EXPECT_EQ(scene_.getObjects().size(), 2U);
        EXPECT_FALSE(sites.front()->geometries().empty());
        EXPECT_FLOAT_EQ(terrainOf(actor.tileObject(fid, leaf).unwrap())->patch()->heights.front(), height);

        // The site stands on the surface, upright, facing east at yaw 0.
        const Eigen::Vector3d up = planet_->cubeFaceToXYZ<f64>(fid, a, b).normalized();
        const Eigen::Matrix3d enu = anchor_.getENUBasis().transpose();
        const Eigen::Vector3d origin = sites.front()->worldOrigin().cast<f64>();
        EXPECT_LT((origin - anchored(anchor_, surface(a, b, height))).norm(), 1.0e-3) << origin.transpose();
        const Eigen::Vector3d east = enu * GlobalPosition::getENUBasisFromDirection(up).col(0);
        EXPECT_LT((sites.front()->worldAxis(utils::AXIS_Y).cast<f64>() - enu * up).norm(), 1.0e-5);
        EXPECT_LT((sites.front()->worldAxis(utils::AXIS_Z).cast<f64>() - east).norm(), 1.0e-5);
    }
}

} // namespace
} // namespace vernon
