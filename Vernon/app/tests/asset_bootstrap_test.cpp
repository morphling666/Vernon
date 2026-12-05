#include "app/asset_bootstrap.h"
#include "model/model_asset_providers.h"
#include "render/material/asset/material_asset.h"
#include "testing/common.h"
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <utility>

namespace vernon {
namespace {

// Graphics Programs are cooked once per graphics target the build has, each copy under its own root.
TEST(AssetBootstrapTest, ExactlyOneBuiltinRootPerGraphicsTargetHoldsTheCookedCubeMapProgram) {
    int roots_with_cube_map = 0;
    for (const auto &root : engineBuiltinAssetRoots()) {
        if (std::filesystem::exists(root / "pipelines/cube_map/cube_map.program.json")) {
            ++roots_with_cube_map;
        }
    }
    int graphics_targets = 0;
#if defined(VERNON_COOKS_OPENGL_PROGRAMS)
    ++graphics_targets;
#endif
#if defined(VERNON_COOKS_VULKAN_PROGRAMS)
    ++graphics_targets;
#endif
#if defined(VERNON_COOKS_DIRECTX_PROGRAMS)
    ++graphics_targets;
#endif
#if defined(VERNON_COOKS_METAL_PROGRAMS)
    ++graphics_targets;
#endif
    EXPECT_EQ(roots_with_cube_map, graphics_targets);
}

// The Program provider finds a Program by its id alone, so each cooked bundle must sit under its id, and no two roots
// may hold copies of an id for the same target.
TEST(AssetBootstrapTest, EveryCookedProgramSitsUnderItsIdOncePerTarget) {
    std::set<std::pair<std::string, std::string>> copies;
    usize bundles = 0;
    for (const auto &root : engineBuiltinAssetRoots()) {
        for (const auto &entry : std::filesystem::recursive_directory_iterator(root)) {
            const std::string filename = entry.path().filename().string();
            if (!entry.is_regular_file() || filename.size() <= 13 ||
                filename.compare(filename.size() - 13, 13, ".program.json") != 0) {
                continue;
            }
            ++bundles;
            std::ifstream input(entry.path());
            const nlohmann::json bundle = nlohmann::json::parse(input, nullptr, false);
            ASSERT_TRUE(bundle.is_object()) << entry.path();
            const std::string id = bundle.value("id", "");
            const std::string target = bundle["target"].value("kind", "");
            const std::filesystem::path directory = entry.path().parent_path().lexically_relative(root);
            EXPECT_EQ(directory.generic_string(), id) << entry.path();
            EXPECT_EQ(filename, directory.filename().string() + ".program.json") << entry.path();
            EXPECT_TRUE(copies.emplace(id, target).second) << id << " is cooked twice for " << target;
        }
    }
    EXPECT_GT(bundles, 0U);
}

TEST(AssetBootstrapTest, ExactlyOneBuiltinRootHoldsEachCookedTexture) {
    for (const char *manifest :
         {"textures/white/white.texture.cooked.json", "cubemaps/Skybox/skybox.texture.cooked.json",
          "textures/landscape/layers.texture.cooked.json"}) {
        int roots_with_texture = 0;
        for (const auto &root : engineBuiltinAssetRoots()) {
            if (std::filesystem::exists(root / manifest)) {
                ++roots_with_texture;
            }
        }
        EXPECT_EQ(roots_with_texture, 1) << manifest;
    }
}

TEST(AssetBootstrapTest, ExactlyOneBuiltinRootHoldsEachCookedModel) {
    for (const char *prefab : {"models/floor.cooked.vprefab", "models/sphere.cooked.vprefab",
                               "models/marry.cooked.vprefab", "models/ball.cooked.vprefab"}) {
        int roots_with_model = 0;
        for (const auto &root : engineBuiltinAssetRoots()) {
            if (std::filesystem::exists(root / prefab)) {
                ++roots_with_model;
            }
        }
        EXPECT_EQ(roots_with_model, 1) << prefab;
    }
}

class BuiltinModelsTest : public AppTestEnvironment {};

TEST_F(BuiltinModelsTest, LoadWithTheirMeshesAndMaterials) {
    for (const char *id : {"models/floor", "models/sphere", "models/marry", "models/ball"}) {
        auto prefab = asset::AssetService::load<PrefabAsset>(id);
        ASSERT_TRUE(prefab) << prefab.unwrap_err();
        usize renderers = 0;
        for (const PrefabAsset::Node &node : prefab.unwrap()->nodes) {
            for (const PrefabAsset::Renderer &renderer : node.renderers) {
                ++renderers;
                auto mesh = asset::AssetService::load<MeshAsset>(renderer.mesh);
                ASSERT_TRUE(mesh) << mesh.unwrap_err();
                for (const auto &[slot, material] : mesh.unwrap()->materials) {
                    auto instance = asset::AssetService::load<render::material::MaterialInstance>(material);
                    EXPECT_TRUE(instance) << id << " slot " << slot << ": " << instance.unwrap_err();
                }
            }
        }
        EXPECT_GT(renderers, 0U) << id;
    }
}

} // namespace
} // namespace vernon
