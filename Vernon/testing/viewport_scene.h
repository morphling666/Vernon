#ifndef VERNON_TESTS_VIEWPORT_SCENE_H
#define VERNON_TESTS_VIEWPORT_SCENE_H

#include "geometry/surface_mesh/shapes.h"
#include "model/import/imported_scene.h"
#include "model/mesh_build.h"
#include "render/material/asset/surface_material.h"
#include "render/readback.h"
#include "scene/render_records.h"
#include "scene/scene_viewport.h"
#include "testing/common.h"

#include <gtest/gtest.h>

#include <memory>

namespace vernon {

/// A `Viewport` (`SceneViewport` or a type wrapping one) of planes 2 m wide in the xz plane under a camera 10 m up the
/// y axis looking down, with +x to the right and -z up on screen, in front of the built-in sky.
template <typename Viewport> class ViewportSceneTest : public AppTestEnvironment {
protected:
    static constexpr u32 size = 64;
    static constexpr u32 center = 32;
    // Where a plane centered 2 m off the axis lands on screen.
    static constexpr u32 offset = 15;

    void SetUp() override {
        world_.addDerivation<TransformHierarchy>();
        world_.addDerivation<RenderProxies>();
        camera_ = spawnPart(
            world_, "camera", {},
            Camera::lookAt(Eigen::Vector3d(0.0, 10.0, 0.0), Eigen::Vector3d::Zero(), -Eigen::Vector3d::UnitZ())
                .unwrap());
        ASSERT_TRUE(world_.set(camera_, CameraLens{}));
        // Exact comparisons between frames need them unjittered.
        auto created = Viewport::create(world_, {size, size}, "cubemaps/skybox", render::Antialiasing::None);
        ASSERT_TRUE(created) << created.unwrap_err();
        viewport_ = std::move(created).unwrap();
        left_ = addPlane({-2.0, 0.0, 0.0});
        right_ = addPlane({2.0, 0.0, 0.0});
    }

    void TearDown() override { viewport_.reset(); }

    static MaterialRef planeMaterial() {
        render::material::UnlitMaterialDesc desc;
        desc.color = Eigen::Vector4f(0.25F, 0.5F, 0.75F, 1.0F);
        auto material = render::material::makeUnlitMaterial(desc);
        EXPECT_TRUE(material) << material.unwrap_err();
        return material ? std::make_shared<const render::material::MaterialInstance>(material.unwrap()) : nullptr;
    }

    /// An entity drawing a plane at `position` in `parent`'s space, owned by it; in world space for none. It owns its
    /// mesh and material records.
    world::Entity addPlane(const Eigen::Vector3d &position, world::Entity parent = {}) {
        const world::Entity entity =
            spawnPart(world_, "plane", parent, utils::RigidTransform<f64, 3>::from({}, position).unwrap());
        auto geometry = buildGeometry(geometry::planeMesh(2.0F, 2.0F));
        EXPECT_TRUE(geometry) << geometry.unwrap_err();
        if (geometry) {
            const Mesh mesh = Mesh::spawn(world_, "plane", entity, std::move(geometry).unwrap()).unwrap();
            const Material material = Material::spawn(world_, "plane", entity, planeMaterial()).unwrap();
            EXPECT_TRUE(world_.set(entity, MeshRenderer{mesh.entity(), {{0, material.entity()}}}));
        }
        return entity;
    }

    void render() {
        auto rendered = viewport_->render(world_, camera_);
        ASSERT_TRUE(rendered) << rendered.unwrap_err();
        auto valid = viewport_->validate();
        ASSERT_TRUE(valid) << valid.unwrap_err();
    }

    /// The entity drawn at the pixel; null where none was.
    world::Entity pick(u32 column, u32 row) {
        auto picked = viewport_->pick({column, row});
        EXPECT_TRUE(picked) << picked.unwrap_err();
        return picked ? picked.unwrap().value_or(world::Entity{}) : world::Entity{};
    }

    cv::Mat display() {
        render();
        auto captured = render::captureTexture(viewport_->display());
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : cv::Mat(size, size, CV_8UC4, cv::Scalar::all(0));
    }

    world::World world_;
    world::Entity camera_;
    std::unique_ptr<Viewport> viewport_;
    world::Entity left_;
    world::Entity right_;
};

} // namespace vernon

#endif
