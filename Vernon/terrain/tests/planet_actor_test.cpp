#include "env.h"
#include "render/scene/terrain_patch.h"
#include "scene/render_records.h"
#include "terrain/landscape_actor.h"
#include "terrain/planet_actor.h"
#include "testing/common.h"
#include "world/name.h"
#include "world/owned_by.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace vernon {
namespace {

using world::Entity;

/// The test catalog: every label the tests place, drawn as one quad at its origin.
PropCatalog testProps() {
    return PropCatalog::load(vernon_base_dir + "assets/tests/props/props.json").expect("the test catalog loads");
}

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
        world_.addDerivation<TransformHierarchy>();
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
        planet_->assignTileData(fid, index, weights, heights, {}, touched);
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

    Eigen::Matrix4d worldFromLocal(Entity entity) const {
        return utils::matrix(world_.get<WorldFromLocal>(entity).expect("placed").get().transform);
    }

    const render::TerrainPatch &patchOf(Entity tile) {
        const Entity mesh = world_.get<MeshRenderer>(tile).expect("a tile draws its patch").get().mesh;
        return *render::geometryPatch(Mesh::cast(world_, mesh).expect("a tile owns its mesh record").geometry());
    }

    /// Whether `owner` owns `entity`, directly or through its owners.
    bool owns(Entity owner, Entity entity) const {
        for (auto owned = world_.get<world::OwnedBy>(entity); owned;
             owned = world_.get<world::OwnedBy>(owned->get().owner)) {
            if (owned->get().owner == owner) {
                return true;
            }
        }
        return false;
    }

    /// Every ground cover clump drawn, as the mesh it draws and its position in terrain space, sorted.
    std::vector<std::pair<std::string, Eigen::Vector3d>> coverClumps() { return coverClumps(world_); }
    static std::vector<std::pair<std::string, Eigen::Vector3d>> coverClumps(world::World &world) {
        std::vector<std::pair<std::string, Eigen::Vector3d>> drawn;
        world.each<MeshInstances, WorldFromLocal>([&](Entity entity, const MeshInstances &instances,
                                                      const WorldFromLocal &world_from_local) {
            std::string label;
            for (auto owned = world.get<world::OwnedBy>(entity); owned && label.empty();
                 owned = world.get<world::OwnedBy>(owned->get().owner)) {
                if (const auto name = world.get<world::Name>(owned->get().owner);
                    name && (name->get().value.rfind("grass_", 0) == 0 || name->get().value.rfind("flower_", 0) == 0)) {
                    label = name->get().value;
                }
            }
            for (const SpaceTransform &instance : instances.transforms) {
                drawn.emplace_back(label,
                                   utils::matrix(compose(world_from_local.transform, instance)).col(3).head<3>());
            }
        });
        std::sort(drawn.begin(), drawn.end(), [](const auto &left, const auto &right) {
            return std::tie(left.first, left.second.x(), left.second.y()) <
                   std::tie(right.first, right.second.x(), right.second.y());
        });
        return drawn;
    }

    std::filesystem::path storage_;
    std::unique_ptr<Planet> planet_;
    world::World world_;
    const GlobalPosition anchor_{10.0, 20.0, 3.0};
};

TEST_F(PlanetActorTest, TilePatchesCarryTheirTilesWaterAndAncestorsAverageIt) {
    Eigen::MatrixX<u8> weights = Eigen::MatrixX<u8>::Zero(terrain_layer_num, resolution * resolution);
    weights.row(static_cast<u32>(TerrainLayerKind::Water)).setConstant(255);
    Eigen::MatrixX<u8> water(terrain_water_channels, resolution * resolution);
    for (u32 cell = 0; cell < resolution * resolution; ++cell) {
        water(0, cell) = static_cast<u8>(100 + (cell % 2) * 60);
        water(1, cell) = terrain_still_flow;
        water(2, cell) = static_cast<u8>(20 + (cell % 2) * 40);
    }
    std::unordered_map<u32, std::unordered_set<TerrainTileId>> touched;
    planet_->assignTileData(fid, leaf, weights, Eigen::MatrixXf::Zero(resolution, resolution), water, touched);
    planet_->getLandscape(fid)->inferTouchedTerrainTiles(touched[fid]);
    const TerrainTile &tile = planet_->loadTile(fid, leaf);
    auto made = terrainTilePatch(*planet_, fid, leaf, tile);
    ASSERT_TRUE(made) << made.unwrap_err();
    const render::TerrainPatch &patch = made.unwrap();
    ASSERT_EQ(patch.water.size(), static_cast<usize>(resolution) * resolution);
    for (u32 cell = 0; cell < resolution * resolution; ++cell) {
        EXPECT_EQ(patch.water[cell], (std::array<u8, 4>{water(0, cell), water(1, cell), water(2, cell), 0})) << cell;
    }

    // The parent box-filters its present child's water, and fills the missing children's quadrants from it as it does
    // their layers.
    const utils::QuadNodeIndex parent{leaf.lod - 1, leaf.u_idx / 2, leaf.v_idx / 2};
    planet_->getLandscape(fid)->bakeAncestors({parent});
    const TerrainTile &ancestor = planet_->loadTile(fid, parent);
    ASSERT_EQ(ancestor.water.cols(), ancestor.layer_weight.cols());
    for (Eigen::Index cell = 0; cell < ancestor.water.cols(); ++cell) {
        EXPECT_EQ(ancestor.water(0, cell), 130) << cell;
        EXPECT_EQ(ancestor.water(1, cell), terrain_still_flow) << cell;
        EXPECT_EQ(ancestor.water(2, cell), 40) << cell;
    }
}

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
    EXPECT_TRUE(patch.water.empty());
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

TEST_F(PlanetActorTest, TilesStandWhereThePlanetPutsThemAroundTheAnchorWhichMovesOnlyTheRoot) {
    author(leaf, [](u32 u, u32 v) { return static_cast<f32>(u + v); });
    PlanetActor actor(planet_.get(), &world_, {}, nullptr, testProps());
    const f64 tiles = 1U << leaf.lod;
    const f64 a = ((leaf.u_idx / tiles) * 2.0) - 1.0;
    const f64 b = ((leaf.v_idx / tiles) * 2.0) - 1.0;

    bool moved = false;
    world::ChangeCursor<ParentFromLocal> cursor = world_.cursor<ParentFromLocal>();
    world::ChangeCursor<MeshResource> meshes = world_.cursor<MeshResource>();
    for (const GlobalPosition &anchor : {anchor_, GlobalPosition{11.0, 19.0, 0.0}}) {
        ASSERT_TRUE(actor.update(anchor, PlanetActor::TileSelection{{fid, leaf}}));
        const Entity tile = actor.tileEntity(fid, leaf).expect("the selected tile is drawn");
        const world::Changes rebuilt = world_.changes(meshes);
        if (moved) {
            EXPECT_EQ(world_.changes(cursor).changed, std::vector<Entity>{actor.root()});
            EXPECT_TRUE(rebuilt.added.empty() && rebuilt.changed.empty() && rebuilt.removed.empty())
                << "moving the anchor rebuilds no patch";
        }
        moved = true;
        (void)world_.changes(cursor);
        const render::TerrainPatch &patch = patchOf(tile);
        const Eigen::Vector3d local = render::terrainPatchPoint(patch, 0.0, 0.0, patch.heights.front());
        const Eigen::Vector4d world = worldFromLocal(tile) * local.homogeneous();
        const Eigen::Vector3d expected = anchored(anchor, surface(a, b, patch.heights.front()));
        EXPECT_LT((world.head<3>() - expected).norm(), 1.0e-6) << world.transpose();
    }
    ASSERT_TRUE(actor.update(GlobalPosition{11.0, 19.0, 0.0}, PlanetActor::TileSelection{{fid, leaf}}));
    EXPECT_TRUE(world_.changes(cursor).changed.empty());
}

TEST_F(PlanetActorTest, TheGroundHeightIsTheDrawnTerrainBelowAWorldPoint) {
    author(leaf, [](u32 u, u32 v) { return static_cast<f32>(u + (10 * v)); });
    PlanetActor actor(planet_.get(), &world_, {}, nullptr, testProps());
    EXPECT_TRUE(actor.groundHeight(0.0, 0.0).is_err());

    // Anchored 3 m above the sphere at grid vertex (1, 2), so the ground below the world origin is that vertex's.
    const f64 tiles = 1U << leaf.lod;
    const auto face = [&](u32 cell, u32 vertex) {
        return (((cell + (vertex / static_cast<f64>(resolution))) / tiles) * 2.0) - 1.0;
    };
    const Eigen::Vector3d up = planet_->cubeFaceToXYZ<f64>(fid, face(leaf.u_idx, 1), face(leaf.v_idx, 2)).normalized();
    const f64 degrees = 180.0 / EIGEN_PI;
    const GlobalPosition anchor{std::asin(up.z()) * degrees, std::atan2(up.y(), up.x()) * degrees, 3.0};
    ASSERT_TRUE(anchor.gpsToUnit().isApprox(up, 1e-12));
    ASSERT_TRUE(actor.update(anchor, PlanetActor::TileSelection{{fid, leaf}}));
    const render::TerrainPatch &patch = patchOf(actor.tileEntity(fid, leaf).expect("the selected tile is drawn"));
    const auto vertex = [&](u32 column, u32 row) { return patch.heights[(row * (resolution + 1)) + column]; };
    auto ground = actor.groundHeight(0.0, 0.0);
    ASSERT_TRUE(ground) << ground.unwrap_err();
    EXPECT_NEAR(ground.unwrap(), vertex(1, 2) - 3.0, 1e-6);

    // Off the anchor, the ground lies below the world point of another vertex.
    const Eigen::Vector3d other = anchored(anchor, surface(face(leaf.u_idx, 3), face(leaf.v_idx, 1), vertex(3, 1)));
    ground = actor.groundHeight(other.x(), other.y());
    ASSERT_TRUE(ground) << ground.unwrap_err();
    // On this small planet a single sample, along the radial through the ground plane, misses by 3.6 cm.
    EXPECT_NEAR(ground.unwrap(), other.z(), 5e-3);
}

TEST_F(PlanetActorTest, SelectionChangesAddAndRemoveOnlyTheTilesThatChanged) {
    const utils::QuadNodeIndex left{leaf.lod, leaf.u_idx - 1, leaf.v_idx};
    const utils::QuadNodeIndex right{leaf.lod, leaf.u_idx + 1, leaf.v_idx};
    {
        PlanetActor actor(planet_.get(), &world_, {}, nullptr, testProps());
        ASSERT_TRUE(actor.update(anchor_, PlanetActor::TileSelection{{fid, left}, {fid, leaf}}));
        // The root, and per tile its entity and the mesh record it owns.
        EXPECT_EQ(world_.size(), 5U);
        const Entity gone = actor.tileEntity(fid, left).expect("the selected tile is drawn");
        const Entity kept = actor.tileEntity(fid, leaf).expect("the selected tile is drawn");
        const Entity kept_mesh = world_.get<MeshRenderer>(kept).expect("a tile draws its patch").get().mesh;
        world::ChangeCursor<MeshResource> meshes = world_.cursor<MeshResource>();
        (void)world_.changes(meshes);

        ASSERT_TRUE(actor.update(anchor_, PlanetActor::TileSelection{{fid, leaf}, {fid, right}}));
        EXPECT_EQ(actor.tileCount(), 2U);
        EXPECT_EQ(world_.size(), 5U);
        EXPECT_FALSE(actor.tileEntity(fid, left));
        EXPECT_FALSE(world_.alive(gone));
        EXPECT_TRUE(actor.tileEntity(fid, right));
        EXPECT_EQ(actor.tileEntity(fid, leaf).expect("still selected"), kept);
        const world::Changes rebuilt = world_.changes(meshes);
        EXPECT_EQ(std::count(rebuilt.changed.begin(), rebuilt.changed.end(), kept_mesh), 0);
        EXPECT_EQ(std::count(rebuilt.removed.begin(), rebuilt.removed.end(), kept_mesh), 0);
        auto valid = world_.validate();
        EXPECT_TRUE(valid) << valid.unwrap_err();
    }
    EXPECT_EQ(world_.size(), 0U);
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

    PlanetActor actor(planet_.get(), &world_, {}, nullptr, testProps());
    const f64 finest = 1U << (leaf.lod + resolution_power);
    const f64 a = (((site_cell.first + 0.5) / finest) * 2.0) - 1.0;
    const f64 b = (((site_cell.second + 0.5) / finest) * 2.0) - 1.0;
    Option<Entity> tile;
    Option<Entity> old_site;
    for (const f32 height : {0.0F, 2.0F}) {
        if (height != 0.0F) {
            author(leaf, [height](u32, u32) { return height; });
        }
        ASSERT_TRUE(actor.update(anchor_, PlanetActor::TileSelection{{fid, leaf}}));
        const std::vector<Entity> sites = actor.siteEntities(fid, leaf);
        ASSERT_EQ(sites.size(), 1U);
        const Entity site = sites.front();
        if (tile) {
            EXPECT_EQ(actor.tileEntity(fid, leaf).expect("still selected"), tile.expect("drawn before"));
            EXPECT_FALSE(world_.alive(old_site.expect("stood before")));
        }
        tile = actor.tileEntity(fid, leaf);
        old_site = site;
        EXPECT_TRUE(owns(tile.expect("drawn"), site));
        usize renderers = 0;
        world_.each<MeshRenderer>(
            [&](Entity entity, const MeshRenderer &) { renderers += owns(site, entity) ? 1 : 0; });
        EXPECT_GT(renderers, 0U) << "the site draws its asset";
        EXPECT_FLOAT_EQ(patchOf(tile.expect("drawn")).heights.front(), height);

        // The site stands on the surface, upright, facing east at yaw 0.
        const Eigen::Vector3d up = planet_->cubeFaceToXYZ<f64>(fid, a, b).normalized();
        const Eigen::Matrix3d enu = anchor_.getENUBasis().transpose();
        const Eigen::Matrix4d pose = worldFromLocal(site);
        const Eigen::Vector3d origin = pose.col(3).head<3>();
        EXPECT_LT((origin - anchored(anchor_, surface(a, b, height))).norm(), 1.0e-6) << origin.transpose();
        const Eigen::Vector3d east = enu * GlobalPosition::getENUBasisFromDirection(up).col(0);
        EXPECT_LT((pose.col(1).head<3>().normalized() - enu * up).norm(), 1.0e-9);
        EXPECT_LT((pose.col(2).head<3>().normalized() - east).norm(), 1.0e-9);
    }
}

TEST_F(PlanetActorTest, ASiteFacesItsYawCounterclockwiseFromEast) {
    const std::pair<u32, u32> site_cell{(leaf.u_idx * resolution) + 1, (leaf.v_idx * resolution) + 1};
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    MeshMetaData rock;
    rock.label = "rock_small_a";
    rock.size_scale = 1.0F;
    // A yaw whose f32 cosine and sine are no unit pair to f64 precision, as a server-baked site had.
    rock.yaw = 3.6614370346069336F;
    cells[site_cell].second.push_back(rock);
    std::unordered_set<TerrainTileId> touched;
    planet_->getLandscape(fid)->fromTerrainCells(cells, touched);
    author(leaf, [](u32, u32) { return 0.0F; });

    PlanetActor actor(planet_.get(), &world_, {}, nullptr, testProps());
    ASSERT_TRUE(actor.update(anchor_, PlanetActor::TileSelection{{fid, leaf}}));
    const std::vector<Entity> sites = actor.siteEntities(fid, leaf);
    ASSERT_EQ(sites.size(), 1U);
    const f64 finest = 1U << (leaf.lod + resolution_power);
    const Eigen::Vector3d up = planet_
                                   ->cubeFaceToXYZ<f64>(fid, (((site_cell.first + 0.5) / finest) * 2.0) - 1.0,
                                                        (((site_cell.second + 0.5) / finest) * 2.0) - 1.0)
                                   .normalized();
    const Eigen::Matrix3d site_enu = GlobalPosition::getENUBasisFromDirection(up);
    const f64 yaw = rock.yaw;
    const Eigen::Vector3d heading =
        anchor_.getENUBasis().transpose() * ((std::cos(yaw) * site_enu.col(0)) + (std::sin(yaw) * site_enu.col(1)));
    EXPECT_LT((worldFromLocal(sites.front()).col(2).head<3>().normalized() - heading).norm(), 1.0e-9);
}

TEST_F(PlanetActorTest, BuildingsDrawTheirKitModulesInstancedOncePerModuleAndTint) {
    const std::pair<u32, u32> site_cell{(leaf.u_idx * resolution) + 1, (leaf.v_idx * resolution) + 1};
    // Two houses of one seed, so their modules share instanced prefabs; laid out as BuildingPayload serializes.
    std::string data;
    const auto put = [&data](const auto &value) { data.append(reinterpret_cast<const char *>(&value), sizeof(value)); };
    put(pcg::building_payload_version);
    put(static_cast<u8>(pcg::BuildingKind::House));
    put(static_cast<u8>(2));
    put(static_cast<u8>(pcg::RoofKind::Gabled));
    put(static_cast<u8>(0));
    put(static_cast<u32>(7));
    const std::vector<f32> ring{-6, -4, 6, -4, 6, 4, -6, 4};
    put(static_cast<i32>(ring.size()));
    for (const f32 value : ring) {
        put(value);
    }
    // A lot fenced all round, so its modules are drawn too.
    const std::vector<f32> lot{-10, -9, 10, 10};
    put(static_cast<i32>(lot.size()));
    for (const f32 value : lot) {
        put(value);
    }
    put(static_cast<u8>(pcg::LotFence::Picket));
    put(static_cast<u8>(pcg::LotFence::Hedge));
    put(static_cast<u8>(0xF));
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    for (const u32 du : {0U, 2U}) {
        MeshMetaData house;
        house.label = "building";
        house.size_scale = 1.0F;
        house.yaw = 0.0F;
        house.payload.archetype = std::string(pcg::building_archetype);
        house.payload.data = data;
        cells[{site_cell.first + du, site_cell.second}].second.push_back(house);
    }
    std::unordered_set<TerrainTileId> touched;
    planet_->getLandscape(fid)->fromTerrainCells(cells, touched);
    author(leaf, [](u32, u32) { return 0.0F; });

    PlanetActor actor(planet_.get(), &world_, {}, nullptr, testProps());
    ASSERT_TRUE(actor.update(anchor_, PlanetActor::TileSelection{{fid, leaf}}));
    pcg::BuildingShape shape = pcg::decodeBuilding(data).unwrap();
    const pcg::BuildingModel model = pcg::buildingModel(shape).unwrap();
    std::unordered_map<std::string, usize> expected;
    for (const pcg::BuildingPart &part : model.parts) {
        expected[pcg::building_module_names[static_cast<u32>(part.module)]] += 2;
    }
    ASSERT_FALSE(expected.empty());
    // Each module's instances sit on one entity per tint, named for the module, among the tile's sites.
    std::unordered_map<std::string, usize> drawn;
    usize buildings = 0;
    for (const Entity site : actor.siteEntities(fid, leaf)) {
        const std::string name = world_.get<world::Name>(site).expect("a site is named").get().value;
        if (name == "building") {
            ++buildings;
            continue;
        }
        world_.each<MeshInstances>([&](Entity entity, const MeshInstances &instances) {
            if (owns(site, entity)) {
                drawn[name] += instances.transforms.size();
            }
        });
    }
    EXPECT_EQ(buildings, 2U);
    for (const auto &[name, count] : expected) {
        // A module of several renderers draws its instances once per renderer.
        EXPECT_EQ(drawn[name] % count, 0U) << name;
        EXPECT_GE(drawn[name], count) << name;
    }
    EXPECT_EQ(drawn.size(), expected.size());
}

TEST_F(PlanetActorTest, ATilesRoadSitesDrawAsOneMeshOnItsGround) {
    const std::pair<u32, u32> site_cell{(leaf.u_idx * resolution) + 1, (leaf.v_idx * resolution) + 1};
    const f64 finest = 1U << (leaf.lod + resolution_power);
    const Eigen::Vector3d up = planet_
                                   ->cubeFaceToXYZ<f64>(fid, (((site_cell.first + 0.5) / finest) * 2.0) - 1.0,
                                                        (((site_cell.second + 0.5) / finest) * 2.0) - 1.0)
                                   .normalized();
    // Two chunks laid out as RoadPayload serializes, in neighbouring cells: a square of street on the ground, and one
    // of bridge deck 2 m up around the anchor.
    constexpr f64 deck_height = 2.0;
    const auto chunk = [&up](f32 x0, f32 grade, u8 surface) {
        std::string data;
        const auto put = [&data](const auto &value) {
            data.append(reinterpret_cast<const char *>(&value), sizeof(value));
        };
        put(pcg::road_payload_version);
        put(up.x());
        put(up.y());
        put(up.z());
        const std::vector<f32> vertices{x0, -1, grade, x0 + 2, -1, grade, x0 + 2, 1, grade, x0, 1, grade};
        put(static_cast<i32>(vertices.size()));
        for (const f32 value : vertices) {
            put(value);
        }
        const std::vector<i32> triangles{0, 1, 2, 0, 2, 3};
        put(static_cast<i32>(triangles.size()));
        for (const i32 value : triangles) {
            put(value);
        }
        put(static_cast<i32>(2));
        put(surface);
        put(surface);
        for (i32 list = 0; list < 4; ++list) {
            put(static_cast<i32>(0));
        }
        return data;
    };
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    for (const u32 du : {0U, 1U}) {
        MeshMetaData road;
        road.label = "road";
        road.size_scale = 1.0F;
        road.payload.archetype = std::string(pcg::road_archetype);
        road.payload.data = du == 0 ? chunk(-1.0F, static_cast<f32>(deck_height),
                                            static_cast<u8>(pcg::RoadSurface::Minor) | pcg::road_deck_flag)
                                    : chunk(3.0F, 0.0F, static_cast<u8>(pcg::RoadSurface::Major));
        cells[{site_cell.first + du, site_cell.second}].second.push_back(road);
    }
    std::unordered_set<TerrainTileId> touched;
    planet_->getLandscape(fid)->fromTerrainCells(cells, touched);
    author(leaf, [](u32, u32) { return 0.0F; });

    PlanetActor actor(planet_.get(), &world_, {}, nullptr, testProps());
    const f64 degrees = 180.0 / EIGEN_PI;
    const GlobalPosition at_deck{std::asin(up.z()) * degrees, std::atan2(up.y(), up.x()) * degrees, 0.0};
    ASSERT_TRUE(actor.update(at_deck, PlanetActor::TileSelection{{fid, leaf}}));
    // A walker stands on the deck from above it, and on the ground from below it.
    const f64 ground = actor.groundHeight(0.0, 0.0).expect("the planet has drawn");
    auto on_deck = actor.surfaceHeight(0.0, 0.0, 10.0);
    ASSERT_TRUE(on_deck) << on_deck.unwrap_err();
    EXPECT_NEAR(on_deck.unwrap(), deck_height + 0.06, 2e-2);
    EXPECT_DOUBLE_EQ(actor.surfaceHeight(0.0, 0.0, deck_height - 0.5).unwrap(), ground);
    usize renderers = 0;
    for (const Entity site : actor.siteEntities(fid, leaf)) {
        if (world_.get<world::Name>(site).expect("a site is named").get().value != "roads") {
            continue;
        }
        if (auto renderer = world_.get<MeshRenderer>(site)) {
            ++renderers;
            EXPECT_EQ(renderer.unwrap().get().materials.size(), pcg::road_slot_count);
        }
    }
    EXPECT_EQ(renderers, 1U);
}

TEST_F(PlanetActorTest, GrassCoversGrassyLeavesWithTallGrassWhereMonstersAppearTheSameEveryTime) {
    // Leaves 8 cells of 2.45 m across, which ground cover splits into 8 chunks per side, on a planet of its own.
    const std::filesystem::path storage = storage_ / "cover";
    Planet planet(100.0, lods, 3, storage);
    constexpr u32 cells = 8;
    Eigen::MatrixXf heights = Eigen::MatrixXf::Zero(cells, cells);
    Eigen::MatrixX<u8> weights = Eigen::MatrixX<u8>::Zero(terrain_layer_num, cells * cells);
    // A lawn's weight, below the lush pockets wildflowers grow in.
    weights.row(static_cast<Eigen::Index>(TerrainLayerKind::Grass)).setConstant(220);
    weights.row(static_cast<Eigen::Index>(TerrainLayerKind::Dirt)).setConstant(35);
    std::unordered_map<u32, std::unordered_set<TerrainTileId>> touched;
    planet.assignTileData(fid, leaf, weights, heights, {}, touched);

    // A monster field 6 m in radius around the leaf's cell (4, 4), whose cells are the finest.
    const std::pair<u32, u32> center{(leaf.u_idx * cells) + 4, (leaf.v_idx * cells) + 4};
    SpawnFieldMetaData field;
    field.category = "monster";
    field.region_kind = "demo_monster";
    field.points = {SpawnFieldPoint{fid, center.first, center.second}};
    field.radius_m = 6.0F;
    field.seed = 1;
    field.density = 0.01F;
    field.max_count = 1;
    field.min_spacing = 0.0F;
    ASSERT_NE(planet.addSpawnField(fid, field, {center}, touched), 0U);
    planet.getLandscape(fid)->inferTouchedTerrainTiles(touched[fid]);

    const f64 finest = 1U << (leaf.lod + 3);
    const Eigen::Vector3d up = planet
                                   .cubeFaceToXYZ<f64>(fid, (((center.first + 0.5) / finest) * 2.0) - 1.0,
                                                       (((center.second + 0.5) / finest) * 2.0) - 1.0)
                                   .normalized();
    // The anchor, and the eye the selection overload grows grass around, stand at the field.
    const f64 degrees = 180.0 / EIGEN_PI;
    const GlobalPosition anchor{std::asin(up.z()) * degrees, std::atan2(up.y(), up.x()) * degrees, 0.0};
    const Eigen::Vector3d field_center = anchor.getENUBasis().transpose() * ((up - anchor.gpsToUnit()) * 100.0);

    PlanetActor actor(&planet, &world_, {}, nullptr, testProps());
    ASSERT_TRUE(actor.update(anchor, PlanetActor::TileSelection{{fid, leaf}}));
    const auto first = coverClumps();
    EXPECT_EQ(first.size(), actor.groundCoverInstanceCount());
    usize tall = 0;
    usize lawn = 0;
    for (const auto &[label, position] : first) {
        const f64 distance = (position - field_center).norm();
        if (label == "grass_tall") {
            ++tall;
            // The rim reaches 1.15 radii where the noise pushes it out, and a clump strays half a cell diagonal.
            EXPECT_LT(distance, (6.0 * 1.15) + 1.8) << "tall grass grows only where monsters appear";
        } else {
            ++lawn;
            EXPECT_TRUE(label == "grass_card_a" || label == "grass_card_b") << label;
            EXPECT_GT(distance, 1.0) << "tall grass replaces the lawn at the field's heart";
        }
    }
    EXPECT_GT(tall, 0U);
    EXPECT_GT(lawn, tall) << "the lawn covers the leaf around the field";

    actor.setGroundCoverRadius(0.0);
    ASSERT_TRUE(actor.update(anchor, PlanetActor::TileSelection{{fid, leaf}}));
    EXPECT_EQ(actor.groundCoverChunkCount(), 0U);
    EXPECT_TRUE(coverClumps().empty());

    actor.setGroundCoverRadius(56.0);
    ASSERT_TRUE(actor.update(anchor, PlanetActor::TileSelection{{fid, leaf}}));
    const auto again = coverClumps();
    ASSERT_EQ(again.size(), first.size());
    for (usize i = 0; i < first.size(); ++i) {
        EXPECT_EQ(again[i].first, first[i].first);
        EXPECT_LT((again[i].second - first[i].second).norm(), 1.0e-9) << "a chunk grows the same clumps every time";
    }
}

TEST_F(PlanetActorTest, VegetationFieldsBloomWithTheirFlowersAmidTheLawn) {
    const std::filesystem::path storage = storage_ / "meadow";
    Planet planet(100.0, lods, 3, storage);
    constexpr u32 cells = 8;
    Eigen::MatrixXf heights = Eigen::MatrixXf::Zero(cells, cells);
    Eigen::MatrixX<u8> weights = Eigen::MatrixX<u8>::Zero(terrain_layer_num, cells * cells);
    // A lawn's weight, below the lush pockets wildflowers grow in.
    weights.row(static_cast<Eigen::Index>(TerrainLayerKind::Grass)).setConstant(220);
    weights.row(static_cast<Eigen::Index>(TerrainLayerKind::Dirt)).setConstant(35);
    std::unordered_map<u32, std::unordered_set<TerrainTileId>> touched;
    planet.assignTileData(fid, leaf, weights, heights, {}, touched);

    // A red flower bed 4 m in radius around the leaf's cell (4, 4).
    const std::pair<u32, u32> center{(leaf.u_idx * cells) + 4, (leaf.v_idx * cells) + 4};
    SpawnFieldMetaData field;
    field.category = "vegetation";
    field.region_kind = "flower_meadow";
    field.points = {SpawnFieldPoint{fid, center.first, center.second}};
    field.radius_m = 4.0F;
    field.seed = 7;
    SpawnTypeMetaData red;
    red.label = "flower_red";
    red.weight = 1.0F;
    red.scale_min = 0.8F;
    red.scale_max = 1.2F;
    field.spawn_types = {red};
    field.density = 1.6F;
    field.max_count = 81;
    field.min_spacing = 0.0F;
    ASSERT_NE(planet.addSpawnField(fid, field, {center}, touched), 0U);
    planet.getLandscape(fid)->inferTouchedTerrainTiles(touched[fid]);

    const f64 finest = 1U << (leaf.lod + 3);
    const Eigen::Vector3d up = planet
                                   .cubeFaceToXYZ<f64>(fid, (((center.first + 0.5) / finest) * 2.0) - 1.0,
                                                       (((center.second + 0.5) / finest) * 2.0) - 1.0)
                                   .normalized();
    const f64 degrees = 180.0 / EIGEN_PI;
    const GlobalPosition anchor{std::asin(up.z()) * degrees, std::atan2(up.y(), up.x()) * degrees, 0.0};
    const Eigen::Vector3d field_center = anchor.getENUBasis().transpose() * ((up - anchor.gpsToUnit()) * 100.0);

    PlanetActor actor(&planet, &world_, {}, nullptr, testProps());
    ASSERT_TRUE(actor.update(anchor, PlanetActor::TileSelection{{fid, leaf}}));
    usize flowers = 0;
    usize lawn = 0;
    for (const auto &[label, position] : coverClumps()) {
        if (label.rfind("flower_", 0) == 0) {
            ++flowers;
            EXPECT_EQ(label, "flower_card_red") << "a bed grows only the flowers its field names";
            EXPECT_LT((position - field_center).norm(), (4.0 * 1.15) + 1.8) << "flowers bloom only in their bed";
        } else {
            ++lawn;
            EXPECT_NE(label, "grass_tall") << "only monster fields grow tall grass";
        }
    }
    EXPECT_GT(flowers, 0U);
    EXPECT_GT(lawn, 0U) << "the lawn still grows around and among the flowers";
}

TEST_F(PlanetActorTest, WildflowersSprinkleOnlyLushGrassAndTheLawnThinsWithItsWeight) {
    constexpr u32 cells = 8;
    const std::pair<u32, u32> center{(leaf.u_idx * cells) + 4, (leaf.v_idx * cells) + 4};
    const f64 finest = 1U << (leaf.lod + 3);
    const Eigen::Vector3d up = planet_
                                   ->cubeFaceToXYZ<f64>(fid, (((center.first + 0.5) / finest) * 2.0) - 1.0,
                                                        (((center.second + 0.5) / finest) * 2.0) - 1.0)
                                   .normalized();
    const f64 degrees = 180.0 / EIGEN_PI;
    const GlobalPosition anchor{std::asin(up.z()) * degrees, std::atan2(up.y(), up.x()) * degrees, 0.0};

    /// The flowers and lawn clumps a leaf grows whose cells all weigh `grass` of grass and the rest dirt.
    const auto grow = [&](u8 grass) {
        world::World world;
        world.addDerivation<TransformHierarchy>();
        Planet planet(100.0, lods, 3, storage_ / ("wild" + std::to_string(grass)));
        Eigen::MatrixXf heights = Eigen::MatrixXf::Zero(cells, cells);
        Eigen::MatrixX<u8> weights = Eigen::MatrixX<u8>::Zero(terrain_layer_num, cells * cells);
        weights.row(static_cast<Eigen::Index>(TerrainLayerKind::Grass)).setConstant(grass);
        weights.row(static_cast<Eigen::Index>(TerrainLayerKind::Dirt)).setConstant(static_cast<u8>(255 - grass));
        std::unordered_map<u32, std::unordered_set<TerrainTileId>> touched;
        planet.assignTileData(fid, leaf, weights, heights, {}, touched);
        planet.getLandscape(fid)->inferTouchedTerrainTiles(touched[fid]);
        PlanetActor actor(&planet, &world, {}, nullptr, testProps());
        EXPECT_TRUE(actor.update(anchor, PlanetActor::TileSelection{{fid, leaf}}));
        std::pair<usize, usize> grown{};
        for (const auto &[label, position] : coverClumps(world)) {
            ++(label.rfind("flower_", 0) == 0 ? grown.first : grown.second);
        }
        return grown;
    };

    const auto [lush_flowers, lush_lawn] = grow(255);
    const auto [lawn_flowers, lawn] = grow(220);
    const auto [clearing_flowers, clearing] = grow(140);
    const auto [bare_flowers, bare] = grow(90);
    EXPECT_GT(lush_flowers, 0U) << "wildflowers sprinkle a lush pocket";
    EXPECT_EQ(lawn_flowers + clearing_flowers + bare_flowers, 0U) << "only lush grass grows wildflowers";
    EXPECT_GT(lawn, clearing) << "the lawn thins in a clearing";
    EXPECT_GT(clearing, 0U);
    EXPECT_EQ(bare, 0U) << "too little grass grows no lawn";
    EXPECT_GT(lush_lawn, 0U) << "the lawn still grows among the wildflowers";
}

TEST_F(PlanetActorTest, ALandscapeTileDrawsOverTheSquareItCoversInItsParentsSpace) {
    const std::filesystem::path storage = std::filesystem::temp_directory_path() / "vernon_landscape_actor_test";
    std::filesystem::remove_all(storage);
    // Leaves are 250 m; the camera stands over leaf (5, 2), which covers x in [250, 500] and y in [-500, -250].
    Landscape landscape(2000.0, 4, 2, storage);
    const Entity ground =
        spawnPart(world_, "ground", {}, utils::RigidTransform<f64, 3>::from({}, {5.0, 0.0, 0.0}).unwrap());
    LandscapeActor actor(&landscape, &world_, ground, nullptr, testProps());
    TerrainCamera camera;
    camera.anchor_from_camera =
        utils::RigidTransform<f64, 3>::from({}, Eigen::Vector3d(300.0, -450.0, 600.0)).expect("a finite pose");
    ASSERT_TRUE(actor.update(camera));
    const Option<Entity> tile = actor.tileEntity(utils::QuadNodeIndex{3, 5, 2});
    ASSERT_TRUE(tile) << "the leaf under the camera is drawn";
    EXPECT_LT((worldFromLocal(*tile).col(3).head<3>() - Eigen::Vector3d(380.0, -375.0, 0.0)).norm(), 1.0e-9);
    const render::TerrainPatch &patch = patchOf(*tile);
    EXPECT_EQ(patch.surface, render::TerrainSurface::Plane);
    EXPECT_NEAR(render::terrainPatchPoint(patch, 0.0, 0.0, 0.0).x(), -125.0, 1.0e-9) << "a patch spans its tile";
}

TEST_F(PlanetActorTest, ALandscapeTileCarriesItsSitesRoadsAndGrassOnItsPlane) {
    // Leaves 16 m across of 8 cells of 2 m, the finest cells too; leaf (5, 2) covers x in [16, 32], y in [-32, -16].
    const std::filesystem::path storage = storage_ / "landscape_dressing";
    Landscape landscape(128.0, 4, 3, storage);
    const utils::QuadNodeIndex flat_leaf{3, 5, 2};
    constexpr f32 ground = 1.5F;
    const std::pair<u32, u32> rock_cell{41, 17};
    const Eigen::Vector3d rock_at(19.0, -29.0, ground);
    // A square of bridge deck 2 m up around its anchor, as RoadPayload serializes it, in the cell under the anchor.
    const Eigen::Vector3d anchor(24.0, -24.0, 0.0);
    constexpr f64 deck_height = 2.0;
    std::string deck;
    const auto put = [&deck](const auto &value) { deck.append(reinterpret_cast<const char *>(&value), sizeof(value)); };
    put(pcg::road_payload_version);
    put(anchor.x());
    put(anchor.y());
    put(anchor.z());
    const std::vector<f32> vertices{-1, -1, deck_height, 1, -1, deck_height, 1, 1, deck_height, -1, 1, deck_height};
    put(static_cast<i32>(vertices.size()));
    for (const f32 value : vertices) {
        put(value);
    }
    const std::vector<i32> triangles{0, 1, 2, 0, 2, 3};
    put(static_cast<i32>(triangles.size()));
    for (const i32 value : triangles) {
        put(value);
    }
    put(static_cast<i32>(2));
    const u8 surface = static_cast<u8>(pcg::RoadSurface::Minor) | pcg::road_deck_flag;
    put(surface);
    put(surface);
    for (i32 list = 0; list < 4; ++list) {
        put(static_cast<i32>(0));
    }

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    MeshMetaData rock;
    rock.label = "rock_small_a";
    rock.size_scale = 1.0F;
    cells[rock_cell].second.push_back(rock);
    MeshMetaData road;
    road.label = "road";
    road.size_scale = 1.0F;
    road.payload.archetype = std::string(pcg::road_archetype);
    road.payload.data = deck;
    cells[landscape.mapToCell(anchor.x(), anchor.y(), 6)].second.push_back(road);
    std::unordered_set<TerrainTileId> touched;
    landscape.getLandscape()->fromTerrainCells(cells, touched);
    constexpr u32 side = 8;
    Eigen::MatrixX<u8> weights = Eigen::MatrixX<u8>::Zero(terrain_layer_num, side * side);
    weights.row(static_cast<Eigen::Index>(TerrainLayerKind::Grass)).setConstant(220);
    weights.row(static_cast<Eigen::Index>(TerrainLayerKind::Dirt)).setConstant(35);
    landscape.assignTileData(flat_leaf, weights, Eigen::MatrixXf::Constant(side, side, ground), {}, touched);
    landscape.getLandscape()->inferTouchedTerrainTiles(touched);

    LandscapeActor actor(&landscape, &world_, {}, nullptr, testProps());
    ASSERT_TRUE(actor.update({flat_leaf}, Eigen::Vector3d(24.0, -24.0, 1.5)));
    usize rocks = 0;
    usize roads = 0;
    for (const Entity site : actor.siteEntities(flat_leaf)) {
        const std::string name = world_.get<world::Name>(site).expect("a site is named").get().value;
        if (name == "rock_small_a") {
            ++rocks;
            // The rock stands on the ground at its cell's center, upright, facing east at yaw 0.
            const Eigen::Matrix4d pose = worldFromLocal(site);
            EXPECT_LT((pose.col(3).head<3>() - rock_at).norm(), 1.0e-6) << pose.col(3).head<3>().transpose();
            EXPECT_LT((pose.col(1).head<3>().normalized() - Eigen::Vector3d::UnitZ()).norm(), 1.0e-9);
            EXPECT_LT((pose.col(2).head<3>().normalized() - Eigen::Vector3d::UnitX()).norm(), 1.0e-9);
        } else if (name == "roads" && world_.has<MeshRenderer>(site)) {
            ++roads;
        }
    }
    EXPECT_EQ(rocks, 1U);
    EXPECT_EQ(roads, 1U);
    // A walker stands on the deck from above it, and on the ground from below it.
    EXPECT_NEAR(actor.surfaceHeight(anchor.x(), anchor.y(), 10.0), deck_height + 0.06, 2e-2);
    EXPECT_DOUBLE_EQ(actor.surfaceHeight(anchor.x(), anchor.y(), deck_height - 0.5), ground);

    const auto clumps = coverClumps();
    ASSERT_FALSE(clumps.empty()) << "the lawn grows on the grassy leaf";
    EXPECT_EQ(clumps.size(), actor.groundCoverInstanceCount());
    for (const auto &[label, position] : clumps) {
        EXPECT_NEAR(position.z(), ground, 1.0e-4) << label << " stands on the ground";
        EXPECT_GE(position.x(), 16.0 - 1.0);
        EXPECT_LE(position.x(), 32.0 + 1.0);
        EXPECT_GE(position.y(), -32.0 - 1.0);
        EXPECT_LE(position.y(), -16.0 + 1.0);
    }
}

TEST_F(PlanetActorTest, TheCameraSelectsTheTilesAroundItWhicheverWayItLooks) {
    // Above the bounds of the leaves around the anchor, which reach 500 m while unloaded, and near enough to them to
    // select them.
    const Eigen::Vector3d above(0.0, 0.0, 800.0);
    PlanetActor actor(planet_.get(), &world_, {}, nullptr, testProps());
    TerrainCamera camera;
    camera.anchor_from_camera = utils::RigidTransform<f64, 3>::from({}, above).expect("a finite pose");
    ASSERT_TRUE(actor.update(anchor_, camera));
    const usize looking_down = actor.tileCount();
    EXPECT_GT(looking_down, 0U) << "a camera above the ground selects it";

    camera.anchor_from_camera =
        utils::RigidTransform<f64, 3>::from(
            utils::Rotation<f64, 3>::from(Eigen::AngleAxisd(EIGEN_PI, Eigen::Vector3d::UnitX()).toRotationMatrix())
                .expect("a rotation"),
            above)
            .expect("a finite pose");
    ASSERT_TRUE(actor.update(anchor_, camera));
    // Selection ignores the view direction (`LandscapeNode::recursiveVisitNode`): the tiles behind a camera stay, so
    // turning around rebuilds nothing, and instance culling keeps what is off screen from drawing.
    EXPECT_EQ(actor.tileCount(), looking_down) << "a camera looking up keeps the ground below it";
}

TEST_F(PlanetActorTest, ACameraIsATerrainCameraWhereItIsPlacedInTerrainSpace) {
    const Entity mount =
        spawnPart(world_, "mount", {}, utils::RigidTransform<f64, 3>::from({}, {1.0, 2.0, 3.0}).unwrap());
    const auto turn =
        utils::Rotation<f64, 3>::from(Eigen::AngleAxisd(EIGEN_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix())
            .expect("a rotation");
    const Entity camera =
        spawnPart(world_, "camera", mount, utils::RigidTransform<f64, 3>::from(turn, {0.0, 0.0, 4.0}).unwrap());
    EXPECT_FALSE(terrainCamera(world_, camera, {}, {640, 480})) << "an entity without a lens is no camera";
    ASSERT_TRUE(world_.set(camera, CameraLens{0.5, 1.0, 50.0}));

    auto made = terrainCamera(world_, camera, {}, {640, 480});
    ASSERT_TRUE(made) << made.unwrap_err();
    const TerrainCamera &terrain = made.unwrap();
    EXPECT_TRUE(terrain.anchor_from_camera.translation().isApprox(Eigen::Vector3d(1.0, 2.0, 7.0)));
    EXPECT_TRUE(terrain.anchor_from_camera.rotation().matrix().isApprox(turn.matrix()));
    EXPECT_EQ(terrain.vertical_fov, 0.5);
    EXPECT_EQ(terrain.z_near, 1.0);
    EXPECT_EQ(terrain.z_far, 50.0);
    EXPECT_EQ(terrain.width, 640.0);
    EXPECT_EQ(terrain.height, 480.0);

    auto in_mount = terrainCamera(world_, camera, mount, {640, 480});
    ASSERT_TRUE(in_mount) << in_mount.unwrap_err();
    EXPECT_TRUE(in_mount.unwrap().anchor_from_camera.translation().isApprox(Eigen::Vector3d(0.0, 0.0, 4.0)));
    EXPECT_TRUE(in_mount.unwrap().anchor_from_camera.rotation().matrix().isApprox(turn.matrix()));
    EXPECT_FALSE(terrainCamera(world_, camera, world_.create(), {640, 480})) << "an unplaced space places no camera";

    ASSERT_TRUE(world_.set(mount, ParentFromLocal{{}, utils::SimilarityTransform<f64, 3>::from({}, 2.0, {}).unwrap()}));
    EXPECT_FALSE(terrainCamera(world_, camera, {}, {640, 480})) << "a scaled camera has no terrain camera";
}
} // namespace
} // namespace vernon
