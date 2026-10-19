#include "arch/asset_bootstrap.h"
#include "arch/ui_system/window.h"
#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "render/pass/environment_pass.h"
#include "render/readback.h"
#include "scene/scene.h"

#include <gtest/gtest.h>

#include <array>

namespace vernon::render {
namespace {

cv::Scalar renderedMean(CubeMapEnvironmentPass &pass, Scene &scene) {
    pass.render();
    auto captured = captureRenderTarget(scene.renderTarget());
    EXPECT_TRUE(captured) << captured.unwrap_err();
    return captured ? cv::mean(captured.unwrap()) : cv::Scalar::all(0.0);
}

// The cube_map vertex stage spills `model` into a uniform block whose planned binding is not 0; a backend that
// leaves the block at binding point 0 reads a zero matrix and draws nothing.
TEST(CubeMapEnvironmentPassTest, SkyboxCoversTheWholeTarget) {
    constexpr int size = 64;
    backend::Runtime::shutdown();
    MainWindow window("CubeMapEnvironmentPassTest", size, size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());
    auto config = createEngineAssetConfig();
    ASSERT_TRUE(config) << config.unwrap_err();
    ASSERT_TRUE(asset::AssetService::init(std::move(config).unwrap()));
    {
        Scene scene("CubeMap environment");
        scene.resize(size, size);
        PerspCameraParam parameters;
        parameters.eye = Eigen::Vector3f(0.0F, 0.0F, 3.0F);
        parameters.focus = Eigen::Vector3f::Zero();
        parameters.width = static_cast<float>(size);
        parameters.height = static_cast<float>(size);
        scene.activeCameraById(scene.addCamera(std::make_shared<PerspectiveCamera>(parameters)));

        CubeMapEnvironmentPass pass(scene.renderContext(), "cubemaps/skybox");
        const cv::Scalar skybox = renderedMean(pass, scene);
        EXPECT_EQ(skybox[3], 255.0);
        EXPECT_GT(skybox[0] + skybox[1] + skybox[2], 0.0);

        const std::array<u8, 4> white{255, 255, 255, 255};
        std::array<TextureCubeUploadDescriptor, texture_cube_face_count> faces;
        for (usize face = 0; face < faces.size(); ++face) {
            faces[face].array_layer = static_cast<u32>(face);
            faces[face].data = white.data();
        }
        TextureCubeMap solid;
        ASSERT_TRUE(
            solid.createTexture(defaultResidentStorage(), TextureCubeMapDescriptor{}, {faces.data(), faces.size()}));
        pass.setCubeMap(solid);
        EXPECT_EQ(renderedMean(pass, scene), cv::Scalar::all(255.0));
    }
    asset::AssetService::destroy();
    window.destroy();
}

// Legacy passes store a render target's bottom row first; `captureRenderTarget` reads them top row first, so the sky
// must come back up-side up to line up with legacy geometry.
TEST(CubeMapEnvironmentPassTest, SkyIsUprightInLegacyRowOrder) {
    constexpr int size = 64;
    constexpr u32 face_size = 4;
    backend::Runtime::shutdown();
    MainWindow window("CubeMapEnvironmentPassOrientationTest", size, size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());
    auto config = createEngineAssetConfig();
    ASSERT_TRUE(config) << config.unwrap_err();
    ASSERT_TRUE(asset::AssetService::init(std::move(config).unwrap()));
    {
        Scene scene("CubeMap orientation");
        scene.resize(size, size);
        PerspCameraParam parameters;
        parameters.eye = Eigen::Vector3f(0.0F, 0.0F, 3.0F);
        parameters.focus = Eigen::Vector3f::Zero();
        parameters.width = static_cast<float>(size);
        parameters.height = static_cast<float>(size);
        scene.activeCameraById(scene.addCamera(std::make_shared<PerspectiveCamera>(parameters)));

        // A side face's first row points to +y; its upper half is red and its lower half blue.
        std::array<u8, face_size * face_size * 4> side{};
        for (u32 texel = 0; texel < face_size * face_size; ++texel) {
            const bool upper = texel / face_size < face_size / 2;
            side[(texel * 4) + (upper ? 0 : 2)] = 255;
            side[(texel * 4) + 3] = 255;
        }
        std::array<TextureCubeUploadDescriptor, texture_cube_face_count> faces;
        for (usize face = 0; face < faces.size(); ++face) {
            faces[face].array_layer = static_cast<u32>(face);
            faces[face].size = {face_size, face_size};
            faces[face].data = side.data();
        }
        TextureCubeMap banded;
        ASSERT_TRUE(banded.createTexture(defaultResidentStorage(), TextureCubeMapDescriptor{{face_size}},
                                         {faces.data(), faces.size()}));
        CubeMapEnvironmentPass pass(scene.renderContext(), banded);
        pass.render();
        auto captured = captureRenderTarget(scene.renderTarget());
        ASSERT_TRUE(captured) << captured.unwrap_err();
        const cv::Mat &bgra = captured.unwrap();
        const cv::Vec4b top = bgra.at<cv::Vec4b>(1, size / 2);
        const cv::Vec4b bottom = bgra.at<cv::Vec4b>(size - 2, size / 2);
        EXPECT_GT(top[2], 200) << "top row " << top;
        EXPECT_LT(top[0], 50) << "top row " << top;
        EXPECT_GT(bottom[0], 200) << "bottom row " << bottom;
        EXPECT_LT(bottom[2], 50) << "bottom row " << bottom;
    }
    asset::AssetService::destroy();
    window.destroy();
}

} // namespace
} // namespace vernon::render
