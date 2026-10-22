#include "geometry/surface_mesh/shapes.h"
#include "render/light/light.h"
#include "render_tables_fixture.h"
#include "scene/scene_render_bridge.h"
#include "utils/transform.hpp"

#include <gtest/gtest.h>

#include <array>
#include <utility>
#include <vector>

namespace vernon {
namespace {

/// The scene feeder's own behavior: what its events and components report. The tables' upkeep is covered by
/// `WorldRenderBridgeTest`.
class SceneRenderBridgeTest : public render::testing::RenderTablesTest {
protected:
    void SetUp() override {
        RenderTablesTest::SetUp();
        scene_.addCamera(camera_);
        bridge_ = std::make_unique<SceneRenderBridge>(scene_, tables_);
    }

    Result<Unit, std::string> validateSource() const override {
        return bridge_ != nullptr ? bridge_->validate() : Result<Unit, std::string>(Ok(unit));
    }
    render::FrameLighting lighting() override { return frameLighting(scene_); }

    /// An object with a component built from `mesh`.
    static std::pair<std::shared_ptr<Object>, MeshComponent *>
    meshObject(const Eigen::Vector3f &position, const MaterialRef &material,
               geometry::SurfaceMesh mesh = geometry::planeMesh(2.0F, 2.0F),
               MeshDocument document = MeshDocument::Drop) {
        auto object = std::make_shared<Object>();
        auto *component = object->addGeometryComponent<MeshComponent>();
        auto built = component->build(std::move(mesh), document);
        EXPECT_TRUE(built) << built.unwrap_err();
        component->setMaterial(material);
        object->translate(position);
        return {object, component};
    }

    MeshComponent *addPlane(const Eigen::Vector3f &position, const MaterialRef &material,
                            geometry::SurfaceMesh mesh = geometry::planeMesh(2.0F, 2.0F),
                            MeshDocument document = MeshDocument::Drop) {
        auto [object, component] = meshObject(position, material, std::move(mesh), document);
        scene_.addObject(object, false);
        objects_.push_back(object);
        return component;
    }

    Scene scene_;
    std::vector<std::shared_ptr<Object>> objects_;
    std::unique_ptr<SceneRenderBridge> bridge_;
};

const Eigen::Vector4f red{0.75F, 0.25F, 0.5F, 1.0F};
const Eigen::Vector4f blue{0.25F, 0.5F, 0.75F, 1.0F};

TEST_F(SceneRenderBridgeTest, TerrainComponentsDrawTheirPatchWhereTheirObjectsAre) {
    auto object = std::make_shared<Object>();
    auto *terrain = object->addGeometryComponent<TerrainComponent>("terrain");
    auto set = terrain->setPatch(facingPatch(2.0));
    ASSERT_TRUE(set) << set.unwrap_err();
    terrain->setMaterial(unlitMaterial(red));
    object->translate({-2.0F, 0.0F, 0.0F});
    scene_.addObject(object, false);
    cv::Mat hdr = render();
    expectColor(hdr, center, center - offset, red.head<3>());
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());

    const MeshHandle resource = terrain->mesh();
    set = terrain->setPatch(facingPatch(8.0));
    ASSERT_TRUE(set) << set.unwrap_err();
    EXPECT_EQ(terrain->mesh(), resource);
    hdr = render();
    expectColor(hdr, center, center, red.head<3>());
    EXPECT_EQ(tables_.geometry().size(), 1U);

    scene_.removeObject(object.get(), false);
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 0U);
    EXPECT_EQ(tables_.geometry().size(), 0U);
    EXPECT_EQ(tables_.materials().size(), 0U);
}

TEST_F(SceneRenderBridgeTest, ComponentsDrawTheirMaterialsWhereTheirObjectsAre) {
    addPlane({-2.0F, 0.0F, 0.0F}, unlitMaterial(red));
    addPlane({2.0F, 0.0F, 0.0F}, litMaterial(blue));
    cv::Mat hdr = render();
    expectColor(hdr, center, center - offset, red.head<3>());
    expectColor(hdr, center, center + offset, blue.head<3>());
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());

    objects_[1]->translate({0.0F, 0.0F, 2.0F});
    hdr = render();
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center + offset, blue.head<3>());
    expectColor(hdr, center, center - offset, red.head<3>());

    scene_.removeObject(objects_[0].get(), false);
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 1U);
    bridge_.reset();
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 0U);
}

TEST_F(SceneRenderBridgeTest, SetMaterialsShowOnTheNextSynchronizeWithoutReuploadingGeometry) {
    auto *component = addPlane(Eigen::Vector3f::Zero(), unlitMaterial(red));
    expectColor(render(), center, center, red.head<3>());
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    component->setMaterial(unlitMaterial(blue));
    expectColor(render(), center, center, blue.head<3>());
    EXPECT_EQ(tables_.materials().size(), 1U);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, uploads);
}

TEST_F(SceneRenderBridgeTest, EditedDocumentsDrawTheirNewRevision) {
    auto *component =
        addPlane(Eigen::Vector3f::Zero(), litMaterial(blue), geometry::planeMesh(2.0F, 2.0F), MeshDocument::Keep);
    expectColor(render(), center, center, blue.head<3>());
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    auto edited = component->edit([](geometry::SurfaceMesh &mesh) -> Result<Unit, std::string> {
        auto positions = mesh.attributes().writable(geometry::attributes::position);
        if (!positions) {
            return Err(std::move(positions).unwrap_err());
        }
        for (Eigen::Vector3f &position : positions.unwrap().get()) {
            position.z() += 2.0F;
        }
        return Ok(unit);
    });
    ASSERT_TRUE(edited) << edited.unwrap_err();
    const cv::Mat hdr = render();
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, blue.head<3>());
    EXPECT_GT(frame_->telemetry().scene.geometry_uploads, uploads);
    EXPECT_EQ(tables_.geometry().size(), 1U);
}

TEST_F(SceneRenderBridgeTest, SelectedObjectsAndTheirDescendantsAreSelectedAndPickByOwner) {
    const std::shared_ptr<Object> parent = meshObject({-2.0F, 0.0F, 0.0F}, unlitMaterial(red)).first;
    const std::shared_ptr<Object> child = meshObject({0.0F, 0.0F, 2.0F}, unlitMaterial(red)).first;
    parent->packIntoGroup(child.get());
    scene_.addObject(parent, false);
    objects_.push_back(child);
    addPlane({2.0F, 0.0F, 0.0F}, unlitMaterial(blue));
    Object *other = objects_.back().get();
    const std::array<std::array<int, 2>, 4> pixels{
        {{center, center - offset}, {center + offset, center - offset}, {center, center + offset}, {center, center}}};

    const std::array<u32, 4> drawn = objectIds(pixels);
    EXPECT_EQ(bridge_->objectAt(drawn[0]).value_or(nullptr), parent.get());
    EXPECT_EQ(bridge_->objectAt(drawn[1]).value_or(nullptr), child.get());
    EXPECT_EQ(bridge_->objectAt(drawn[2]).value_or(nullptr), other);
    EXPECT_EQ(drawn[3], 0U);
    EXPECT_FALSE(bridge_->objectAt(drawn[3]));

    bridge_->setSelection({parent.get()});
    const std::array<u32, 4> selected = objectIds(pixels);
    EXPECT_EQ(selected[0], drawn[0] | render::selected_object_bit);
    EXPECT_EQ(selected[1], drawn[1] | render::selected_object_bit);
    EXPECT_EQ(selected[2], drawn[2]);
    EXPECT_EQ(bridge_->objectAt(selected[1]).value_or(nullptr), child.get());

    bridge_->setSelection({});
    EXPECT_EQ(objectIds(pixels), drawn);
}

TEST_F(SceneRenderBridgeTest, FrameInputsComeFromTheActiveCameraAndTheFirstSun) {
    scene_.addLight(
        std::make_shared<DirectionalLight>(Eigen::Vector3f(0.0F, -1.0F, -1.0F), Eigen::Vector3f(1.0F, 2.0F, 3.0F)));
    const render::FrameLighting lighting = frameLighting(scene_);
    EXPECT_TRUE(lighting.direction.isApprox(Eigen::Vector3f(0.0F, 1.0F, 1.0F).normalized()));
    EXPECT_EQ(lighting.radiance, Eigen::Vector3f(1.0F, 2.0F, 3.0F));

    camera_->translate({1.0F, 2.0F, 3.0F});
    const render::FrameView view = frameView(*camera_);
    EXPECT_FALSE(camera_->position().isApprox(Eigen::Vector3f(0.0F, 10.0F, 0.0F)));
    EXPECT_EQ(view.position, camera_->position().cast<f64>());
    const Eigen::Vector4f world(4.0F, -5.0F, 6.0F, 1.0F);
    Eigen::Vector4f relative = world;
    relative.head<3>() -= view.position.cast<f32>();
    EXPECT_TRUE((view.view * relative).isApprox(camera_->view() * world, 1.0e-5F));
    EXPECT_EQ(view.projection, camera_->projection());
}

} // namespace
} // namespace vernon
