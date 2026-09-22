#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "program/core/program_binding.h"
#include "program/core/program_invocation.h"
#include "program/core/program_provider.h"
#include "render/pass/environment_pass.h"
#include "render/render_pass.h"
#include "render/texture.h"
#include "render/texture_storage.h"
#include "tests/common.h"

#include <gtest/gtest.h>

#include <array>
#include <filesystem>

namespace vernon {
namespace {

class ProgramGraphicsTest : public AppTestEnvironment {};

TEST_F(ProgramGraphicsTest, LoadsAndInvokesGraphicsProgram) {
    const auto root = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "graphics" / "opengl_triangle";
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
    descriptor.usage = render::TextureUsage::ColorAttachment | render::TextureUsage::TransferSource;
    render::Texture2D target;
    ASSERT_TRUE(target.createTexture(render::defaultResidentStorage(), descriptor, {}));

    program::ProgramBindingSet bindings(executable.unwrap());
    program::ProgramBufferBinding position;
    position.buffer = vertices.bufferHandle();
    position.dtype = VERNON_DATA_F32;
    position.access = VERNON_ACCESS_READ;
    position.shape = {3, 2};
    position.byte_strides = {2 * sizeof(float), sizeof(float)};
    position.byte_size = vertices.byteSize();
    position.retained_resource = std::make_shared<render::StreamBufferObject>(vertices);
    ASSERT_TRUE(bindings.bind("position", position));
    ASSERT_TRUE(bindings.validate());
    ASSERT_FALSE(bindings.bind("missing", position));
    ASSERT_FALSE(bindings.bind("position", position));
    program::ProgramInvocation invocation(bindings);
    auto target_view = target.deviceViewHandle();
    ASSERT_TRUE(target_view) << target_view.unwrap_err();
    program::ProgramColorTargetBinding color_target;
    color_target.location = 0;
    color_target.view = target_view.unwrap();
    color_target.extent = target.descriptor().size;
    color_target.load_operation = program::ProgramAttachmentLoadOperation::Clear;
    color_target.clear_color = {0.0F, 0.5F, 0.0F, 1.0F};
    color_target.retained_resource = std::make_shared<render::Texture2D>(target);
    ASSERT_TRUE(invocation.target(std::move(color_target)));
    ASSERT_TRUE(invocation.setVertexCount(3));
    auto invoked = invocation.invoke();
    ASSERT_TRUE(invoked) << invoked.unwrap_err();

    auto captured = render::captureTexture(target);
    ASSERT_TRUE(captured) << captured.unwrap_err();
    const cv::Mat pixels = std::move(captured).unwrap();
    const cv::Vec4b center = pixels.at<cv::Vec4b>(16, 16);
    EXPECT_GT(center[2], 200);
    EXPECT_GT(center[3], 200);
    const cv::Vec4b corner = pixels.at<cv::Vec4b>(0, 0);
    EXPECT_GT(corner[1], 100);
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
    glViewport(0, 0, scene.width(), scene.height());
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    while (glGetError() != GL_NO_ERROR) {
    }
    pass.render();
    EXPECT_EQ(glGetError(), GL_NO_ERROR);
    ASSERT_TRUE(pass.setCubeMap("cubemaps/skybox"));
    pass.render();
    EXPECT_EQ(glGetError(), GL_NO_ERROR);
}

} // namespace
} // namespace vernon
