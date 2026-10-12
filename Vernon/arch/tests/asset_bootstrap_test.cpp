#include "arch/asset_bootstrap.h"
#include <filesystem>
#include <gtest/gtest.h>

namespace vernon {
namespace {

TEST(AssetBootstrapTest, ExactlyOneBuiltinRootHoldsTheCookedCubeMapProgram) {
    int roots_with_cube_map = 0;
    for (const auto &root : engineBuiltinAssetRoots()) {
        if (std::filesystem::exists(root / "shaders/cube_map/cube_map.program.json")) {
            ++roots_with_cube_map;
        }
    }
    EXPECT_EQ(roots_with_cube_map, 1);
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

} // namespace
} // namespace vernon
