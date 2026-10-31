#include "api/api_runtime.h"
#include "api/generated/vernon_api_cpp.h"
#include "api/scene_file.h"
#include "env.h"
#include "model/import/imported_scene.h"
#include "model/model_asset_providers.h"
#include "render/material/asset/material_provider.h"
#include "terrain/landscape_terrain.h"
#include "terrain/planet_terrain.h"
#include "world/owned_by.h"
#include "world/transform_hierarchy.h"
#include "world/transient.h"

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

namespace vernon::api {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

/// A planet 1 km in radius with 4 levels of 4x4-cell tiles, its storage in a folder of its own, and a camera 800 m
/// above the terrain's anchor looking down at it, from where it selects the tiles around the anchor.
class TerrainTest : public ::testing::Test {
protected:
    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/"};
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();

        folder_ = std::filesystem::temp_directory_path() /
                  ("vernon_terrain_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(folder_ / "terrain_data");
        world_.addDerivation<TransformHierarchy>();
        terrain_ = spawnPart(world_, "terrain", {}, Rigid::from({}, {10.0, 0.0, 0.0}).unwrap());
        ASSERT_TRUE(world_.set(terrain_, planet()));
        camera_ = spawnPart(world_, "camera", {}, Rigid::from({}, {10.0, 0.0, 800.0}).unwrap());
        ASSERT_TRUE(world_.set(camera_, CameraLens{}));
    }

    void TearDown() override {
        asset::AssetService::destroy();
        std::filesystem::remove_all(folder_);
    }

    PlanetTerrain planet() const {
        PlanetTerrain planet;
        planet.storage = (folder_ / "terrain_data").string();
        planet.radius = 1000.0;
        planet.lod_count = 4;
        planet.resolution_power = 2;
        planet.latitude = 10.0;
        planet.longitude = 20.0;
        return planet;
    }

    /// A landscape 2 km across with 4 levels of 4x4-cell tiles, in the planet's storage folder.
    LandscapeTerrain landscape() const {
        LandscapeTerrain landscape;
        landscape.storage = (folder_ / "terrain_data").string();
        landscape.length = 2000.0;
        landscape.lod_count = 4;
        landscape.resolution_power = 2;
        return landscape;
    }

    std::unique_ptr<Terrain> drawn() {
        auto made = Terrain::create(world_, terrain_);
        EXPECT_TRUE(made) << made.unwrap_err();
        if (!made) {
            return nullptr;
        }
        auto updated = made.unwrap()->update(camera_, {640, 480});
        EXPECT_TRUE(updated) << updated.unwrap_err();
        EXPECT_GT(made.unwrap()->tileCount(), 0U) << "a camera looking down sees the ground";
        return std::move(made).unwrap();
    }

    Rigid rootPlacement(const Terrain &terrain) const {
        return *transformAs<Rigid>(world_.get<ParentFromLocal>(terrain.root())->get().transform);
    }

    std::filesystem::path folder_;
    world::World world_;
    world::Entity terrain_;
    world::Entity camera_;
};

TEST_F(TerrainTest, TheTilesSitUnderTheTerrainsEntityAndAreNotSaved) {
    const std::unique_ptr<Terrain> terrain = drawn();
    ASSERT_NE(terrain, nullptr);
    const world::Entity root = terrain->root();
    EXPECT_EQ(world_.get<ParentFromLocal>(root)->get().parent, terrain_);
    EXPECT_EQ(world_.get<world::OwnedBy>(root)->get().owner, terrain_);
    EXPECT_TRUE(world_.get<world::Transient>(root));
    EXPECT_TRUE(terrain->groundHeight(0.0, 0.0));

    const std::filesystem::path file = folder_ / "terrain.scene.json";
    auto written = writeSceneFile(world_, file);
    ASSERT_TRUE(written) << written.unwrap_err();
    std::stringstream text;
    text << std::ifstream(file).rdbuf();
    EXPECT_NE(text.str().find("\"storage\": \"terrain_data\""), std::string::npos) << text.str();
    EXPECT_EQ(text.str().find("\"planet\""), std::string::npos) << "the tiles' root is saved:\n" << text.str();

    world::World loaded;
    loaded.addDerivation<TransformHierarchy>();
    auto read = readSceneFile(loaded, file);
    ASSERT_TRUE(read) << read.unwrap_err();
    EXPECT_EQ(loaded.size(), 2U) << "only the terrain and the camera are saved";
    const world::Entity entity = *loaded.find(*world_.id(terrain_));
    const PlanetTerrain &again = loaded.get<PlanetTerrain>(entity)->get();
    EXPECT_TRUE(std::filesystem::equivalent(again.storage, planet().storage)) << again.storage;
    EXPECT_EQ(again.lod_count, 4U);
    EXPECT_EQ(again.latitude, 10.0);

    auto redrawn = Terrain::create(loaded, entity);
    ASSERT_TRUE(redrawn) << redrawn.unwrap_err();
    auto updated = redrawn.unwrap()->update(*loaded.find(*world_.id(camera_)), {640, 480});
    ASSERT_TRUE(updated) << updated.unwrap_err();
    EXPECT_EQ(redrawn.unwrap()->tileCount(), terrain->tileCount());
}

TEST_F(TerrainTest, DestroyingTheTerrainOrItsEntityDestroysTheTiles) {
    const usize before = world_.size();
    std::unique_ptr<Terrain> terrain = drawn();
    ASSERT_NE(terrain, nullptr);
    EXPECT_GT(world_.size(), before);
    terrain.reset();
    EXPECT_EQ(world_.size(), before);

    terrain = drawn();
    ASSERT_NE(terrain, nullptr);
    ASSERT_TRUE(world_.destroy(terrain_));
    EXPECT_EQ(world_.size(), before - 1);
    EXPECT_FALSE(terrain->update(camera_, {640, 480})) << "a terrain whose entity is gone draws nothing";
    terrain.reset();
    EXPECT_EQ(world_.size(), before - 1);
}

TEST_F(TerrainTest, ANewAnchorMovesTheTerrainAndANewPlanetIsBuiltAnew) {
    const std::unique_ptr<Terrain> terrain = drawn();
    ASSERT_NE(terrain, nullptr);
    const world::Entity root = terrain->root();
    const Rigid placed = rootPlacement(*terrain);

    PlanetTerrain moved = planet();
    moved.latitude = 11.0;
    ASSERT_TRUE(world_.set(terrain_, moved));
    ASSERT_TRUE(terrain->update(camera_, {640, 480}));
    EXPECT_EQ(terrain->root(), root);
    EXPECT_FALSE(rootPlacement(*terrain).rotation().matrix().isApprox(placed.rotation().matrix()));

    PlanetTerrain larger = moved;
    larger.radius = 2000.0;
    ASSERT_TRUE(world_.set(terrain_, larger));
    ASSERT_TRUE(terrain->update(camera_, {640, 480}));
    EXPECT_NE(terrain->root(), root);
    EXPECT_FALSE(world_.alive(root)) << "the old planet's tiles are gone";
}

TEST_F(TerrainTest, AnEntityWithoutATerrainOrStorageHasNoTerrain) {
    EXPECT_FALSE(Terrain::create(world_, camera_));
    PlanetTerrain nowhere = planet();
    nowhere.storage.clear();
    ASSERT_TRUE(world_.set(terrain_, nowhere));
    EXPECT_FALSE(Terrain::create(world_, terrain_));

    ASSERT_TRUE(world_.remove<PlanetTerrain>(terrain_));
    LandscapeTerrain empty = landscape();
    empty.length = 0.0;
    ASSERT_TRUE(world_.set(terrain_, empty));
    EXPECT_FALSE(Terrain::create(world_, terrain_));
}

TEST_F(TerrainTest, ALandscapeDrawsFlatTilesUnderItsEntityAndSavesOnlyItsFields) {
    ASSERT_TRUE(world_.remove<PlanetTerrain>(terrain_));
    ASSERT_TRUE(world_.set(terrain_, landscape()));
    const std::unique_ptr<Terrain> terrain = drawn();
    ASSERT_NE(terrain, nullptr);
    const world::Entity root = terrain->root();
    EXPECT_EQ(world_.get<ParentFromLocal>(root)->get().parent, terrain_);
    EXPECT_TRUE(world_.get<world::Transient>(root));
    EXPECT_TRUE(rootPlacement(*terrain).translation().isZero()) << "the landscape's frame is its entity's";
    auto ground = terrain->groundHeight(300.0, -450.0);
    ASSERT_TRUE(ground) << ground.unwrap_err();
    EXPECT_EQ(ground.unwrap(), 0.0) << "a landscape never baked is flat";

    const std::filesystem::path file = folder_ / "landscape.scene.json";
    auto written = writeSceneFile(world_, file);
    ASSERT_TRUE(written) << written.unwrap_err();
    std::stringstream text;
    text << std::ifstream(file).rdbuf();
    EXPECT_NE(text.str().find("\"vernon:Landscape\""), std::string::npos) << text.str();
    EXPECT_NE(text.str().find("\"storage\": \"terrain_data\""), std::string::npos) << text.str();
    EXPECT_EQ(text.str().find("\"landscape\""), std::string::npos) << "the tiles' root is saved:\n" << text.str();

    world::World loaded;
    loaded.addDerivation<TransformHierarchy>();
    auto read = readSceneFile(loaded, file);
    ASSERT_TRUE(read) << read.unwrap_err();
    const world::Entity entity = *loaded.find(*world_.id(terrain_));
    EXPECT_EQ(loaded.get<LandscapeTerrain>(entity)->get().length, 2000.0);
    auto redrawn = Terrain::create(loaded, entity);
    ASSERT_TRUE(redrawn) << redrawn.unwrap_err();
    auto updated = redrawn.unwrap()->update(*loaded.find(*world_.id(camera_)), {640, 480});
    ASSERT_TRUE(updated) << updated.unwrap_err();
    EXPECT_EQ(redrawn.unwrap()->tileCount(), terrain->tileCount());
}

TEST_F(TerrainTest, TradingThePlanetForALandscapeBuildsItAnew) {
    const std::unique_ptr<Terrain> terrain = drawn();
    ASSERT_NE(terrain, nullptr);
    const world::Entity root = terrain->root();
    ASSERT_TRUE(world_.set(terrain_, landscape()));
    EXPECT_FALSE(terrain->update(camera_, {640, 480})) << "an entity with both terrains draws neither";
    EXPECT_EQ(terrain->root(), root);

    ASSERT_TRUE(world_.remove<PlanetTerrain>(terrain_));
    ASSERT_TRUE(terrain->update(camera_, {640, 480}));
    EXPECT_FALSE(world_.alive(root)) << "the planet's tiles are gone";
    EXPECT_GT(terrain->tileCount(), 0U);
    EXPECT_EQ(terrain->groundHeight(0.0, 0.0).unwrap(), 0.0);
}

TEST_F(TerrainTest, DestroyingTheWorldDestroysItsTerrains) {
    VernonEngineWorld world{};
    ASSERT_EQ(vernon_engine_v0_world_create(&world), VERNON_ENGINE_STATUS_OK);
    world::World &inner = worldTable().find(world.bits, "world").unwrap().get();
    const world::Entity entity = spawnPart(inner, "terrain", {}, Rigid{});
    ASSERT_TRUE(inner.set(entity, planet()));
    VernonEngineTerrain terrain{};
    ASSERT_EQ(vernon_engine_v0_terrain_create(world, toC(entity), &terrain), VERNON_ENGINE_STATUS_OK);
    f64 height = 0.0;
    EXPECT_NE(vernon_engine_v0_terrain_ground_height(terrain, 0.0, 0.0, &height), VERNON_ENGINE_STATUS_OK)
        << "a terrain that never drew has no ground";
    ASSERT_EQ(vernon_engine_v0_world_destroy(world), VERNON_ENGINE_STATUS_OK);
    EXPECT_EQ(vernon_engine_v0_terrain_destroy(terrain), VERNON_ENGINE_STATUS_INVALID_HANDLE);
}

} // namespace
} // namespace vernon::api
