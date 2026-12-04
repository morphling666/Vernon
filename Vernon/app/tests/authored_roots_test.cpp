#include "app/asset_bootstrap.h"
#include "asset/asset_document.h"
#include "env.h"
#include "model/import/importer.h"
#include "model/model_asset_providers.h"
#include "model/model_import.h"
#include "physics/physics_assets.h"
#include "render/material/asset/material_provider.h"

#include <gtest/gtest.h>

#include <chrono>
#include <fstream>

namespace vernon {
namespace {

class AuthoredRootsTest : public ::testing::Test {
protected:
    void SetUp() override {
        const auto suffix = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        layer2_ = std::filesystem::temp_directory_path() / ("vernon_authored_" + suffix);
        derived_ = std::filesystem::temp_directory_path() / ("vernon_derived_" + suffix);
        start();
    }
    void TearDown() override {
        asset::AssetService::destroy();
        std::filesystem::remove_all(layer2_);
        std::filesystem::remove_all(derived_);
    }
    void start() {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/"};
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
    }

    std::filesystem::path layer2_;
    std::filesystem::path derived_;
};

TEST_F(AuthoredRootsTest, TheEditorLoadsLayerTwoThroughItsDerivedData) {
    auto scene = importFile(vernon_base_dir + "assets/tests/models/gltf/simple_skin/scene.gltf");
    ASSERT_TRUE(scene) << scene.unwrap_err();
    ASSERT_TRUE(importScene(scene.unwrap(), asset::AssetId("tests/skin"), layer2_ / "skin",
                            {"scene.gltf", 0, "gltf", {}}, false));

    auto first = mountAuthoredRoots({layer2_}, derived_);
    ASSERT_TRUE(first) << first.unwrap_err();
    EXPECT_GT(first.unwrap().compiled, 0U);
    auto prefab = asset::AssetService::load<PrefabAsset>(asset::AssetId("tests/skin"));
    ASSERT_TRUE(prefab) << prefab.unwrap_err();
    // Derived assets load from the cache, documents from the authored root.
    for (const PrefabAsset::Node &node : prefab.unwrap()->nodes) {
        for (const PrefabAsset::Renderer &renderer : node.renderers) {
            auto mesh = asset::AssetService::load<MeshAsset>(renderer.mesh);
            ASSERT_TRUE(mesh) << mesh.unwrap_err();
            for (const auto &[slot, material] : mesh.unwrap()->materials) {
                EXPECT_TRUE(asset::AssetService::load<render::material::MaterialInstance>(material))
                    << material.string();
            }
        }
    }

    // A later session finds the cache up to date and derives nothing again.
    asset::AssetService::destroy();
    start();
    auto second = mountAuthoredRoots({layer2_}, derived_);
    ASSERT_TRUE(second) << second.unwrap_err();
    EXPECT_EQ(second.unwrap().compiled, 0U);
    EXPECT_EQ(second.unwrap().up_to_date, first.unwrap().compiled);
    EXPECT_TRUE(asset::AssetService::load<PrefabAsset>(asset::AssetId("tests/skin")));
}

TEST_F(AuthoredRootsTest, ReloadingSeesEditsAndReDerivesOnlyWhatChanged) {
    auto scene = importFile(vernon_base_dir + "assets/tests/models/gltf/cube/cube2.gltf");
    ASSERT_TRUE(scene) << scene.unwrap_err();
    ASSERT_TRUE(importScene(scene.unwrap(), asset::AssetId("tests/cube"), layer2_ / "cube",
                            {"cube2.gltf", 0, "gltf", {}}, false));
    ASSERT_TRUE(mountAuthoredRoots({layer2_}, derived_));
    auto before = asset::AssetService::load<PrefabAsset>(asset::AssetId("tests/cube"));
    ASSERT_TRUE(before) << before.unwrap_err();

    const std::filesystem::path prefab = layer2_ / "cube/cube.prefab.json";
    nlohmann::json json = asset::readDocument(prefab).expect("readable");
    json["nodes"][0]["name"] = "renamed";
    std::ofstream(prefab, std::ios::trunc) << json.dump(2);
    const auto config = []() -> Result<asset::AssetServiceConfig, std::string> {
        asset::AssetServiceConfig made;
        for (auto added : {render::material::addMaterialAssetProviders(made), addSceneAssetProviders(made)}) {
            if (!added) {
                return Err(std::move(added).unwrap_err());
            }
        }
        made.mounts = {vernon_base_dir + "assets/builtin/"};
        return Ok(std::move(made));
    };
    auto reloaded = reloadAuthoredRoots(config, {layer2_}, derived_);
    ASSERT_TRUE(reloaded) << reloaded.unwrap_err();
    EXPECT_EQ(reloaded.unwrap().compiled, 1U);
    auto after = asset::AssetService::load<PrefabAsset>(asset::AssetId("tests/cube"));
    ASSERT_TRUE(after) << after.unwrap_err();
    EXPECT_EQ(after.unwrap()->nodes.front().name, "renamed");
    // What was loaded before stays as it was for its holders.
    EXPECT_NE(before.unwrap()->nodes.front().name, "renamed");
}

TEST(PackagedLayoutTest, LoadsTheBuiltinsFromCookedRootsAlone) {
    for (const std::filesystem::path &root : engineBuiltinAssetRoots(AssetLayout::Packaged)) {
        EXPECT_NE(root.lexically_normal(),
                  std::filesystem::path(vernon_base_dir + "assets/builtin/").lexically_normal())
            << "a packaged layout mounts no authored root";
    }
    asset::AssetServiceConfig config;
    ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
    ASSERT_TRUE(addSceneAssetProviders(config));
    ASSERT_TRUE(physics::addPhysicsAssetProviders(config));
    for (const std::filesystem::path &root : engineBuiltinAssetRoots(AssetLayout::Packaged)) {
        if (std::filesystem::is_directory(root)) {
            config.mounts.push_back(root);
        }
    }
    auto initialized = asset::AssetService::init(std::move(config));
    ASSERT_TRUE(initialized) << initialized.unwrap_err();
    EXPECT_TRUE(asset::AssetService::load<render::material::MaterialInstance>(asset::AssetId("materials/demo/ball")));
    EXPECT_TRUE(asset::AssetService::load<physics::MotorAsset>(asset::AssetId("robots/go2/hip_motor")));
    auto go2 = asset::AssetService::load<PrefabAsset>(asset::AssetId("robots/go2"));
    ASSERT_TRUE(go2) << go2.unwrap_err();
    for (const PrefabAsset::Collision &collision : go2.unwrap()->collisions) {
        EXPECT_TRUE(asset::AssetService::load<physics::ColliderAsset>(collision.collider))
            << collision.collider.string();
    }
    for (const PrefabAsset::Actuator &actuator : go2.unwrap()->actuators) {
        EXPECT_TRUE(asset::AssetService::load<physics::MotorAsset>(actuator.motor)) << actuator.motor.string();
    }
    asset::AssetService::destroy();
}

} // namespace
} // namespace vernon
