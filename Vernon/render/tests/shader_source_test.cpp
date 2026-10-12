#include "asset/asset_service.h"
#include "render/shader/asset/shader_provider.h"
#include "tests/common.h"

namespace vernon::render {
namespace {

class ShaderSourceTest : public AppTestEnvironment {};

TEST_F(ShaderSourceTest, RegistersOpenGLCompilerArtifactsThroughAssetService) {
    constexpr const char *vertex_source = R"glsl(#version 330
layout(location = 0) in vec3 dsl_vertex_arg_0;

void main() {
    gl_Position = vec4(dsl_vertex_arg_0, 1.0);
}
)glsl";
    constexpr const char *fragment_source = R"glsl(#version 330
layout(location = 0) out vec4 dsl_fragment_result_0;

void main() {
    dsl_fragment_result_0 = vec4(0.2, 0.4, 0.8, 1.0);
}
)glsl";

    auto provider = asset::AssetService::provider<ShaderProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    auto registered = provider.unwrap().get().registerShaderSource(asset::AssetId("dsl/runtime_test"), vertex_source,
                                                                   fragment_source);
    ASSERT_TRUE(registered) << registered.unwrap_err();

    auto loaded = asset::AssetService::load<Shader>("dsl/runtime_test");
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    EXPECT_NE(loaded.unwrap()->getProgramID(), 0);
}

TEST_F(ShaderSourceTest, RejectsInvalidGeneratedSourceWithoutPublishingAsset) {
    auto provider = asset::AssetService::provider<ShaderProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    auto registered = provider.unwrap().get().registerShaderSource(
        asset::AssetId("dsl/invalid"), "#version 330\nthis is not GLSL", "#version 330\nvoid main() {}");
    ASSERT_FALSE(registered);
    EXPECT_FALSE(provider.unwrap().get().library().hasShader("dsl/invalid"));
}

TEST(ShaderProviderTest, IgnoresRetiredShaderJsonOnMount) {
    ShaderProvider provider;
    const std::filesystem::path root = std::filesystem::path(VERNON_RENDER_TEST_ASSET_ROOT) / "legacy_shader";
    ASSERT_TRUE(provider.mount(root));
}

} // namespace
} // namespace vernon::render
