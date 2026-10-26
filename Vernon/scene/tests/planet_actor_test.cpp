#include "render/scene/terrain_patch.h"
#include "scene/landscape_actor.h"
#include "scene/planet_actor.h"
#include "scene/render_records.h"
#include "tests/common.h"
#include "world/owned_by.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <unordered_map>
#include <unordered_set>

namespace vernon {
namespace {

using world::Entity;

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

    std::filesystem::path storage_;
    std::unique_ptr<Planet> planet_;
    world::World world_;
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

TEST_F(PlanetActorTest, TilesStandWhereThePlanetPutsThemAroundTheAnchorWhichMovesOnlyTheRoot) {
    author(leaf, [](u32 u, u32 v) { return static_cast<f32>(u + v); });
    PlanetActor actor(planet_.get(), &world_, {}, nullptr);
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
    PlanetActor actor(planet_.get(), &world_, {}, nullptr);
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
        PlanetActor actor(planet_.get(), &world_, {}, nullptr);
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

    PlanetActor actor(planet_.get(), &world_, {}, nullptr);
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

    PlanetActor actor(planet_.get(), &world_, {}, nullptr);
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

TEST_F(PlanetActorTest, ALandscapeTileDrawsOverTheSquareItCoversInItsParentsSpace) {
    const std::filesystem::path storage = std::filesystem::temp_directory_path() / "vernon_landscape_actor_test";
    std::filesystem::remove_all(storage);
    // Leaves are 250 m; the camera stands over leaf (5, 2), which covers x in [250, 500] and y in [-500, -250].
    Landscape landscape(2000.0, 4, 2, storage);
    const Entity ground =
        spawnPart(world_, "ground", {}, utils::RigidTransform<f64, 3>::from({}, {5.0, 0.0, 0.0}).unwrap());
    LandscapeActor actor(&landscape, &world_, ground, nullptr);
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

TEST_F(PlanetActorTest, TheCameraSelectsTheTilesInItsView) {
    // Above the bounds of the leaves around the anchor, which reach 500 m while unloaded, and near enough to them to
    // select them.
    const Eigen::Vector3d above(0.0, 0.0, 800.0);
    PlanetActor actor(planet_.get(), &world_, {}, nullptr);
    TerrainCamera camera;
    camera.anchor_from_camera = utils::RigidTransform<f64, 3>::from({}, above).expect("a finite pose");
    ASSERT_TRUE(actor.update(anchor_, camera));
    EXPECT_GT(actor.tileCount(), 0U) << "a camera looking down sees the ground";

    camera.anchor_from_camera =
        utils::RigidTransform<f64, 3>::from(
            utils::Rotation<f64, 3>::from(Eigen::AngleAxisd(EIGEN_PI, Eigen::Vector3d::UnitX()).toRotationMatrix())
                .expect("a rotation"),
            above)
            .expect("a finite pose");
    ASSERT_TRUE(actor.update(anchor_, camera));
    EXPECT_EQ(actor.tileCount(), 0U) << "a camera looking up sees the sky";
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
