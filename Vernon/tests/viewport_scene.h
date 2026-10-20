#ifndef VERNON_TESTS_VIEWPORT_SCENE_H
#define VERNON_TESTS_VIEWPORT_SCENE_H

#include "geometry/surface_mesh/plane_mesh.h"
#include "render/material/asset/surface_material.h"
#include "render/readback.h"
#include "tests/common.h"

#include <gtest/gtest.h>

#include <memory>
#include <vector>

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
        PerspCameraParam param;
        param.eye = Eigen::Vector3f(0.0F, 10.0F, 0.0F);
        param.focus = Eigen::Vector3f::Zero();
        param.width = static_cast<f32>(size);
        param.height = static_cast<f32>(size);
        scene_.addCamera(std::make_shared<PerspectiveCamera>(param, -Eigen::Vector3f::UnitZ()));
        auto created = Viewport::create(scene_, {size, size}, "cubemaps/skybox");
        ASSERT_TRUE(created) << created.unwrap_err();
        viewport_ = std::move(created).unwrap();
        left_ = addPlane({-2.0F, 0.0F, 0.0F});
        right_ = addPlane({2.0F, 0.0F, 0.0F});
    }

    void TearDown() override { viewport_.reset(); }

    static std::shared_ptr<Object> plane(const Eigen::Vector3f &position) {
        auto object = std::make_shared<Object>();
        auto mesh = std::make_shared<geometry::NonDeformableMesh>();
        geometry::PlaneMeshCreator(2.0F, 2.0F).build(mesh.get());
        auto *component = object->addGeometryComponent<NonDeformableMeshComponent>();
        component->setMesh(mesh);
        render::material::UnlitMaterialDesc desc;
        desc.color = Eigen::Vector4f(0.25F, 0.5F, 0.75F, 1.0F);
        auto material = render::material::makeUnlitMaterial(desc);
        EXPECT_TRUE(material) << material.unwrap_err();
        if (material) {
            component->setMaterial(std::make_shared<const render::material::MaterialInstance>(material.unwrap()));
        }
        object->translate(position);
        return object;
    }

    Object *addPlane(const Eigen::Vector3f &position) {
        objects_.push_back(plane(position));
        scene_.addObject(objects_.back(), false);
        return objects_.back().get();
    }

    void render() {
        auto rendered = viewport_->render();
        ASSERT_TRUE(rendered) << rendered.unwrap_err();
        auto valid = viewport_->validate();
        ASSERT_TRUE(valid) << valid.unwrap_err();
    }

    /// Null where nothing is picked.
    Object *pick(u32 column, u32 row) {
        auto picked = viewport_->pick({column, row});
        EXPECT_TRUE(picked) << picked.unwrap_err();
        return picked ? picked.unwrap().value_or(nullptr) : nullptr;
    }

    cv::Mat display() {
        render();
        auto captured = render::captureTexture(viewport_->display());
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : cv::Mat(size, size, CV_8UC4, cv::Scalar::all(0));
    }

    Scene scene_;
    std::unique_ptr<Viewport> viewport_;
    std::vector<std::shared_ptr<Object>> objects_;
    Object *left_{nullptr};
    Object *right_{nullptr};
};

} // namespace vernon

#endif
