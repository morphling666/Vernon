#include "asset/asset_service.h"
#include "render/asset/render_asset_provider.h"
#include "tests/common.h"

#include "render/asset/shader/pipeline_asset.h"
#include "render/graphics_runtime.h"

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

TEST(PipelineProviderTest, IgnoresRetiredPipelineBundleFiles) {
    PipelineProvider provider;
    ASSERT_TRUE(provider.initialize());
    const std::filesystem::path root = std::filesystem::path(VERNON_PIPELINE_TEST_ASSET_ROOT) / "legacy_ignored";
    ASSERT_TRUE(provider.mount(root));
    EXPECT_FALSE(provider.load(asset::AssetId("pipelines/legacy"), {}));
    provider.shutdown();
}

TEST(ShaderProviderTest, IgnoresRetiredShaderJsonOnMount) {
    ShaderProvider provider;
    const std::filesystem::path root = std::filesystem::path(VERNON_PIPELINE_TEST_ASSET_ROOT) / "legacy_shader";
    ASSERT_TRUE(provider.mount(root));
}

#if defined(VERNON_HAS_COOKED_PIPELINE_TEST_ASSETS)
TEST_F(ShaderSourceTest, LoadsAndInvokesUnifiedGraphicsPipelineAsset) {
    const std::filesystem::path root =
        std::filesystem::path(VERNON_COOKED_PIPELINE_TEST_ASSET_ROOT) / "opengl_triangle";

    auto provider = asset::AssetService::provider<PipelineProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    ASSERT_TRUE(provider.unwrap().get().mount(root));
    auto asset = asset::AssetService::load<PipelineAsset>("pipelines/triangle");
    ASSERT_TRUE(asset) << asset.unwrap_err();
    auto pipeline = asset.unwrap()->resolve({});
    ASSERT_TRUE(pipeline) << pipeline.unwrap_err();

    const std::array<float, 6> positions = {-0.75f, -0.75f, 0.75f, -0.75f, 0.0f, 0.75f};
    AttributeStream stream;
    stream.layout.stride = 2 * sizeof(float);
    stream.layout.count = 3;
    stream.base_ptr = positions.data();
    StreamBufferObject vertices;
    vertices.createStreamBuffer(stream);

    Texture2DDescriptor descriptor;
    descriptor.size = {32, 32};
    descriptor.format = TextureFormat::RGBA8;
    descriptor.pixel_format = TexturePixelFormat::RGBA;
    descriptor.data_type = TextureDataType::UInt8;
    descriptor.usage = TextureUsage::RenderTarget;
    Texture2D target;
    ASSERT_TRUE(target.createTexture(GraphicsRuntime::residentTextures(), descriptor, {}));

    PipelineInvocation invocation(*pipeline.unwrap());
    ASSERT_TRUE(invocation.bind("position", vertices));
    ASSERT_FALSE(invocation.bind("missing", vertices));
    ASSERT_TRUE(invocation.target(target));
    auto invoked = invocation.invoke();
    ASSERT_TRUE(invoked) << invoked.unwrap_err();
    vernonRuntimeSynchronize(&GraphicsRuntime::pipelineRuntime());

    const cv::Mat pixels = captureTexture(target);
    const cv::Vec4b center = pixels.at<cv::Vec4b>(16, 16);
    EXPECT_GT(center[2], 200);
    EXPECT_GT(center[3], 200);
}

#if defined(VERNON_HAS_CPU_PIPELINE_TEST_ASSET)
TEST(PipelineProviderTest, RejectsDuplicatePipelineAssetIds) {
    const std::filesystem::path root = std::filesystem::path(VERNON_COOKED_PIPELINE_TEST_ASSET_ROOT) / "cpu_scale";

    PipelineProvider provider;
    ASSERT_TRUE(provider.initialize());
    ASSERT_TRUE(provider.mount(root));
    auto mounted = provider.mount(root);
    ASSERT_FALSE(mounted);
    EXPECT_NE(mounted.unwrap_err().find("Duplicate pipeline asset id"), std::string::npos);
    provider.shutdown();
}
#endif
#endif

} // namespace
} // namespace vernon::render
