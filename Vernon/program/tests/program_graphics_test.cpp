#include "asset/asset_service.h"
#include "program/program_binding.h"
#include "program/program_provider.h"
#include "render/graphics_runtime.h"
#include "render/render_pass.h"
#include "tests/common.h"

#include <gtest/gtest.h>

#include <array>
#include <filesystem>

namespace vernon {
namespace {

class ProgramGraphicsTest : public AppTestEnvironment {};

TEST_F(ProgramGraphicsTest, LoadsAndInvokesGraphicsProgram) {
    const auto root = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "opengl_triangle";
    auto provider = asset::AssetService::provider<program::ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    ASSERT_TRUE(provider.unwrap().get().mount(root));
    auto asset = asset::AssetService::load<program::ProgramAsset>("pipelines/triangle");
    ASSERT_TRUE(asset) << asset.unwrap_err();
    auto executable = asset.unwrap()->resolve();
    ASSERT_TRUE(executable) << executable.unwrap_err();

    const std::array<float, 6> positions{-0.75F, -0.75F, 0.75F, -0.75F, 0.0F, 0.75F};
    render::AttributeStream stream;
    stream.layout.stride = 2 * sizeof(float);
    stream.layout.count = 3;
    stream.base_ptr = positions.data();
    render::StreamBufferObject vertices;
    vertices.createStreamBuffer(stream);

    render::Texture2DDescriptor descriptor;
    descriptor.size = {32, 32};
    descriptor.format = render::TextureFormat::RGBA8UNorm;
    descriptor.usage = render::TextureUsage::ColorAttachment;
    render::Texture2D target;
    ASSERT_TRUE(target.createTexture(render::GraphicsRuntime::residentTextures(), descriptor, {}));

    program::ProgramBindingSet bindings(executable.unwrap());
    ASSERT_TRUE(bindings.bind("position", vertices));
    ASSERT_TRUE(bindings.validate());
    ASSERT_FALSE(bindings.bind("missing", vertices));
    ASSERT_FALSE(bindings.bind("position", vertices));
    program::ProgramInvocation invocation(bindings);
    ASSERT_TRUE(invocation.target(0, target));
    invocation.setVertexCount(3);
    auto invoked = invocation.invoke();
    ASSERT_TRUE(invoked) << invoked.unwrap_err();

    const cv::Mat pixels = render::captureTexture(target);
    const cv::Vec4b center = pixels.at<cv::Vec4b>(16, 16);
    EXPECT_GT(center[2], 200);
    EXPECT_GT(center[3], 200);
}

TEST_F(ProgramGraphicsTest, InvokesCookedCubeMapProgramThroughRenderPass) {
    Scene scene("CubeMap Program integration");
    scene.resize(64, 64);
    PerspCameraParam parameters;
    parameters.eye = Eigen::Vector3f(0.0F, 0.0F, 3.0F);
    parameters.focus = Eigen::Vector3f::Zero();
    parameters.width = 64.0F;
    parameters.height = 64.0F;
    auto camera = std::make_shared<PerspectiveCamera>(parameters);
    const CameraId camera_id = scene.addCamera(camera);
    scene.activeCameraById(camera_id);

    render::CubeMapEnvironmentPass pass(scene.renderContext(), "cubemaps/skybox");
    scene.framebuffer().bind();
    glViewport(0, 0, scene.width(), scene.height());
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    while (glGetError() != GL_NO_ERROR) {
    }
    pass.render();
    EXPECT_EQ(glGetError(), GL_NO_ERROR);
    ASSERT_TRUE(pass.setCubeMap("cubemaps/skybox"));
    pass.render();
    EXPECT_EQ(glGetError(), GL_NO_ERROR);
    scene.framebuffer().unbind();
}

} // namespace
} // namespace vernon
