#ifndef VERNON_RENDER_TESTS_RENDER_TABLES_FIXTURE_H
#define VERNON_RENDER_TESTS_RENDER_TABLES_FIXTURE_H

#include "asset/asset_service.h"
#include "render/camera.h"
#include "render/frame/frame_graph.h"
#include "render/material/asset/surface_material.h"
#include "render/readback.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "render/texture/texture_storage.h"
#include "scene/imported_mesh.h"
#include "scene/render_tables.h"
#include "scene/scene_render_bridge.h"
#include "tests/common.h"

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <filesystem>
#include <memory>
#include <utility>

namespace vernon::render::testing {

/// Planes 2 m wide in the xz plane under a camera 10 m up the y axis looking down, with +x to the right and -z up on
/// screen. Lighting is ambient only, so a lit surface shows its base color and an unlit one its color. Subclasses
/// hand their source's changes to the tables in `collect`.
class RenderTablesTest : public AppTestEnvironment {
protected:
    static constexpr u32 size = 64;
    static constexpr int center = 32;
    // Where a plane centered 2 m off the axis lands on screen.
    static constexpr int offset = 15;

    void SetUp() override {
        PerspCameraParam param;
        param.eye = Eigen::Vector3f(0.0F, 10.0F, 0.0F);
        param.focus = Eigen::Vector3f::Zero();
        param.width = static_cast<f32>(size);
        param.height = static_cast<f32>(size);
        camera_ = std::make_shared<PerspectiveCamera>(param, -Eigen::Vector3f::UnitZ());

        Texture2DDescriptor descriptor;
        descriptor.size = {size, size};
        descriptor.format = TextureFormat::RGBA8UNorm;
        descriptor.usage = TextureUsage::ColorAttachment | TextureUsage::TransferSource;
        ASSERT_TRUE(display_.createTexture(defaultResidentStorage(), descriptor, {}));
    }

    void TearDown() override {
        frame_.reset();
        if (!scratch_.empty()) {
            std::filesystem::remove_all(scratch_);
        }
    }

    virtual void collect() {}
    virtual Result<Unit, std::string> validateSource() const { return Ok(unit); }
    virtual FrameLighting lighting() { return {}; }

    void synchronize() {
        collect();
        auto synchronized = tables_.synchronize();
        ASSERT_TRUE(synchronized) << synchronized.unwrap_err();
        for (auto valid : {tables_.validate(), validateSource()}) {
            ASSERT_TRUE(valid) << valid.unwrap_err();
        }
    }

    /// Synchronizes, renders and returns the HDR color, RGBA32F with row 0 at the top.
    cv::Mat render() {
        synchronize();
        if (frame_ == nullptr) {
            auto compiled =
                FrameGraph::compile({{size, size}}, tables_.renderScene(), tables_.geometry(), tables_.materials());
            EXPECT_TRUE(compiled) << compiled.unwrap_err();
            if (!compiled) {
                return {};
            }
            frame_ = std::move(compiled).unwrap();
        }
        FrameLighting frame_lighting = lighting();
        frame_lighting.ambient = Eigen::Vector3f::Ones();
        auto rendered = frame_->render(vernon::frameView(*camera_), frame_lighting, {}, display_);
        EXPECT_TRUE(rendered) << rendered.unwrap_err();
        auto finished = frame_->finish();
        EXPECT_TRUE(finished) << finished.unwrap_err();
        auto valid = frame_->validate();
        EXPECT_TRUE(valid) << valid.unwrap_err();
        auto captured = captureFloatTexels(frame_->hdrColor());
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : cv::Mat(size, size, CV_32FC4, cv::Scalar::all(0.0));
    }

    /// The object ids the frame wrote at `pixels`, rows and columns.
    template <usize N> std::array<u32, N> objectIds(const std::array<std::array<int, 2>, N> &pixels) {
        render();
        std::array<u32, N> texels{};
        for (usize at = 0; at < N; ++at) {
            auto texel = captureUIntTexel(frame_->objectIds(), pixels[at][1], pixels[at][0]);
            EXPECT_TRUE(texel) << texel.unwrap_err();
            texels[at] = texel ? texel.unwrap() : 0;
        }
        return texels;
    }

    static void expectColor(const cv::Mat &hdr, int row, int column, const Eigen::Vector3f &color) {
        ASSERT_FALSE(hdr.empty());
        const auto texel = hdr.at<cv::Vec4f>(row, column);
        for (int channel = 0; channel < 3; ++channel) {
            EXPECT_NEAR(texel[channel], color[channel], 2.0F / 255.0F) << row << "," << column << " " << channel;
        }
    }

    static MaterialRef share(Result<material::MaterialInstance, std::string> built) {
        EXPECT_TRUE(built) << built.unwrap_err();
        return built ? std::make_shared<const material::MaterialInstance>(std::move(built).unwrap()) : nullptr;
    }

    static MaterialRef unlitMaterial(const Eigen::Vector4f &color) {
        material::UnlitMaterialDesc desc;
        desc.color = color;
        return share(material::makeUnlitMaterial(desc));
    }

    static MaterialRef litMaterial(const Eigen::Vector4f &base_color) {
        material::LitMaterialDesc desc;
        desc.base_color = base_color;
        desc.metallic = 0.0F;
        desc.roughness = 0.5F;
        return share(material::makeLitMaterial(desc));
    }

    /// A 2x1 image imported with nearest sampling: alpha 0 on the left texel and 255 on the right one.
    material::MaterialTexture importHalfMask() {
        cv::Mat image(1, 2, CV_8UC4, cv::Scalar(255, 255, 255, 0));
        image.at<cv::Vec4b>(0, 1) = cv::Vec4b(255, 255, 255, 255);
        const std::filesystem::path path = scratch() / "half.png";
        EXPECT_TRUE(cv::imwrite(path.string(), image));
        SamplerDescriptor2D nearest;
        nearest.min_filter = SamplerFilter::Nearest;
        nearest.mag_filter = SamplerFilter::Nearest;
        nearest.mipmap_mode = SamplerMipmapMode::Nearest;
        auto provider = asset::AssetService::provider<Texture2DProvider>();
        EXPECT_TRUE(provider) << provider.unwrap_err();
        auto imported = provider.unwrap().get().import(path, nearest, {TextureContent::Color, false, false});
        EXPECT_TRUE(imported) << imported.unwrap_err();
        return {imported.unwrap().id(), nearest};
    }

    /// The 2 m plane of `planeMesh(2, 2)` with every point weighted fully to joint 1, so its skin needs two joints.
    static geometry::SurfaceMesh skinnedQuad() {
        ImportedMesh quad;
        quad.points = {{-1, 0, -1}, {-1, 0, 1}, {1, 0, 1}, {1, 0, -1}};
        quad.joints.assign(4, Eigen::Vector4i(1, 0, 0, 0));
        quad.weights.assign(4, Eigen::Vector4f(1, 0, 0, 0));
        quad.addFace({{0}, {1}, {2}, {3}}, 0);
        auto described = describeImportedMesh(quad, "skinned quad");
        EXPECT_TRUE(described) << described.unwrap_err();
        return std::move(described).unwrap();
    }

    /// `mesh`'s mesh moved by `offset`.
    static std::shared_ptr<const geometry::SurfaceMesh> translated(const MeshHandle &mesh,
                                                                   const Eigen::Vector3f &offset) {
        geometry::SurfaceMesh moved = *mesh.row().unwrap().get().value.mesh;
        for (Eigen::Vector3f &position : moved.attributes().writable(geometry::attributes::position).unwrap().get()) {
            position += offset;
        }
        return std::make_shared<const geometry::SurfaceMesh>(std::move(moved));
    }

    /// A flat patch `side` meters across facing the camera on a planet large enough not to bend it visibly.
    static std::shared_ptr<const TerrainPatch> facingPatch(f64 side) {
        constexpr f64 planet_radius = 6.4e6;
        constexpr u32 resolution = 4;
        TerrainPatch patch;
        patch.face.col(0) = Eigen::Vector3d::UnitX();
        patch.face.col(1) = -Eigen::Vector3d::UnitZ();
        patch.face.col(2) = Eigen::Vector3d::UnitY();
        patch.extent = side / planet_radius;
        patch.radius = planet_radius;
        patch.resolution = resolution;
        patch.heights.assign(static_cast<usize>(resolution + 1) * (resolution + 1), 0.0F);
        patch.layer_weights.assign(static_cast<usize>(resolution) * resolution, {0, 0, 0, 0});
        return std::make_shared<const TerrainPatch>(std::move(patch));
    }

    std::shared_ptr<PerspectiveCamera> camera_;
    RenderTables tables_;
    std::unique_ptr<FrameGraph> frame_;
    Texture2D display_;

private:
    const std::filesystem::path &scratch() {
        if (scratch_.empty()) {
            scratch_ =
                std::filesystem::temp_directory_path() /
                ("vernon_render_tables_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            std::filesystem::create_directories(scratch_);
        }
        return scratch_;
    }

    std::filesystem::path scratch_;
};

} // namespace vernon::render::testing

#endif
