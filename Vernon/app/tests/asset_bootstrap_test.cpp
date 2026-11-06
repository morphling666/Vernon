#include "app/asset_bootstrap.h"
#include "model/model_asset_providers.h"
#include "render/material/asset/material_asset.h"
#include "testing/common.h"
#include <filesystem>
#include <gtest/gtest.h>

namespace vernon {
namespace {

// Graphics Programs are cooked once per graphics target the build has, each copy under its own root.
TEST(AssetBootstrapTest, ExactlyOneBuiltinRootPerGraphicsTargetHoldsTheCookedCubeMapProgram) {
    int roots_with_cube_map = 0;
    for (const auto &root : engineBuiltinAssetRoots()) {
        if (std::filesystem::exists(root / "shaders/cube_map/cube_map.program.json")) {
            ++roots_with_cube_map;
        }
    }
    int graphics_targets = 1;
#if defined(VERNON_HAS_VULKAN_RUNTIME)
    ++graphics_targets;
#endif
#if defined(VERNON_HAS_DIRECTX12_RUNTIME)
    ++graphics_targets;
#endif
#if defined(VERNON_HAS_METAL_RUNTIME)
    ++graphics_targets;
#endif
    EXPECT_EQ(roots_with_cube_map, graphics_targets);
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
    for (const char *prefab :
         {"models/floor.vprefab", "models/sphere.vprefab", "models/marry.vprefab", "models/ball.vprefab"}) {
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
