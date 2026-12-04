#include "env.h"
#include "model/asset_cook.h"
#include "model/import/importer.h"
#include "model/model_artifact.h"
#include "model/model_asset_providers.h"
#include "model/model_import.h"
#include "model/prefab_cook.h"
#include "render/material/asset/material_provider.h"
#include "utils/file_io.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <fstream>

namespace vernon {
namespace {

std::filesystem::path temporary(const std::string &name) {
    static std::atomic<u64> counter{0};
    return std::filesystem::temp_directory_path() /
           ("vernon_asset_cook_" + name + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
            "_" + std::to_string(counter++));
}

template <typename T> std::string encoded(const T &asset) {
    BinarySerializer out;
    encode(out, asset).expect("a cooked asset encodes");
    return out.str();
}

class AssetCookTest : public ::testing::Test {
protected:
    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/"};
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
    }
    void TearDown() override {
        asset::AssetService::destroy();
        std::filesystem::remove_all(source_);
        std::filesystem::remove_all(cooked_);
    }

    CookSummary cook() const {
        auto summary = cookAssets({source_}, cooked_, assetCookKinds());
        EXPECT_TRUE(summary) << summary.unwrap_err();
        return summary ? summary.unwrap() : CookSummary{};
    }

    std::filesystem::path source_ = temporary("source");
    std::filesystem::path cooked_ = temporary("cooked");
};

TEST_F(AssetCookTest, ImportedModelsCookToWhatTheDirectSplitBuilds) {
    const std::string model = "assets/third_party/KayKit_Adventurers/Characters/gltf/Knight.glb";
    const std::string fallback = "assets/tests/models/gltf/simple_skin/scene.gltf";
    const std::string file = std::filesystem::exists(vernon_base_dir + model) ? model : fallback;
    auto scene = importFile(vernon_base_dir + file);
    ASSERT_TRUE(scene) << scene.unwrap_err();
    const asset::AssetId id("models/knight");
    ASSERT_TRUE(importScene(scene.unwrap(), id, source_ / "knight", {file, 0, "gltf", {}}, false));

    const CookSummary first = cook();
    EXPECT_GT(first.compiled, 1U);
    EXPECT_EQ(first.up_to_date, 0U);

    std::vector<asset::AssetId> materials;
    LeafNames leaves;
    for (const ImportedMaterial &material : scene.unwrap().materials) {
        materials.emplace_back(id.string() + "/materials/" + leaves.take(material.name, "material"));
    }
    auto direct = splitScene(scene.unwrap(), id, materials);
    ASSERT_TRUE(direct) << direct.unwrap_err();
    for (const auto &[mesh_id, mesh] : direct.unwrap().meshes) {
        auto cooked = readArtifact<MeshAsset>(cooked_ / (mesh_id.string() + ".cooked.vmesh"));
        ASSERT_TRUE(cooked) << cooked.unwrap_err();
        EXPECT_EQ(encoded(cooked.unwrap()), encoded(mesh)) << mesh_id.string();
    }
    for (const auto &[skeleton_id, skeleton] : direct.unwrap().skeletons) {
        EXPECT_TRUE(readArtifact<SkeletonAsset>(cooked_ / (skeleton_id.string() + ".cooked.vskeleton")))
            << skeleton_id.string();
    }
    for (const auto &[animation_id, animation] : direct.unwrap().animations) {
        auto cooked = readArtifact<AnimationAsset>(cooked_ / (animation_id.string() + ".cooked.vanimation"));
        ASSERT_TRUE(cooked) << cooked.unwrap_err();
        EXPECT_EQ(encoded(cooked.unwrap()), encoded(animation)) << animation_id.string();
    }
    auto prefab = readArtifact<PrefabAsset>(cooked_ / "models/knight.cooked.vprefab");
    ASSERT_TRUE(prefab) << prefab.unwrap_err();
    EXPECT_EQ(prefabJson(id, prefab.unwrap()).expect("writes"),
              prefabJson(id, direct.unwrap().prefab).expect("writes"));

    // Nothing changed, so nothing recooks; editing one mesh's settings recooks that mesh alone.
    const CookSummary second = cook();
    EXPECT_EQ(second.compiled, 0U);
    EXPECT_EQ(second.up_to_date, first.compiled);
    const asset::AssetId edited = direct.unwrap().meshes.front().first;
    const std::filesystem::path document =
        source_ / "knight" / (edited.string().substr(id.string().size() + 1) + std::string(mesh_document_suffix));
    nlohmann::json json = asset::readDocument(document).expect("readable");
    json["build"] = {{"crease_angle", 10.0}};
    std::ofstream(document, std::ios::trunc) << json.dump(2);
    const CookSummary third = cook();
    EXPECT_EQ(third.compiled, 1U);
}

TEST_F(AssetCookTest, OneIdPerKindAndOneWriterPerFile) {
    auto scene = importFile(vernon_base_dir + "assets/tests/models/gltf/cube/cube2.gltf");
    ASSERT_TRUE(scene) << scene.unwrap_err();
    ASSERT_TRUE(importScene(scene.unwrap(), asset::AssetId("models/cube"), source_ / "a", {"cube2.gltf", 0, "gltf", {}},
                            false));
    ASSERT_TRUE(importScene(scene.unwrap(), asset::AssetId("models/cube"), source_ / "b", {"cube2.gltf", 0, "gltf", {}},
                            false));
    auto twice = cookAssets({source_}, cooked_, assetCookKinds());
    ASSERT_FALSE(twice);
    EXPECT_NE(twice.unwrap_err().find("also declared"), std::string::npos) << twice.unwrap_err();
}

} // namespace
} // namespace vernon
