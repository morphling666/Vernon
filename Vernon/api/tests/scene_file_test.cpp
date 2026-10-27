#include "api/api_runtime.h"
#include "api/scene_file.h"
#include "api/transform_abi.h"
#include "scene/procedural_mesh.h"
#include "scene/render_components.h"
#include "scene/transform_hierarchy.h"
#include "utils/format.hpp"
#include "world/name.h"
#include "world/owned_by.h"
#include "world/schedule.h"
#include "world/transient.h"

#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <string_view>

namespace vernon::api {
namespace {

SpaceTransform translation(f64 x, f64 y, f64 z) {
    VernonEngineTransform transform{};
    transform.kind = VERNON_ENGINE_TRANSFORM_KIND_RIGID;
    transform.rotation = toC(Eigen::Matrix3d::Identity().eval());
    transform.translation = VernonEngineVec3d{x, y, z};
    return fromC(transform).unwrap();
}

constexpr std::string_view camera_and_sun = R"({
  "format": "vernon.scene",
  "version": 1,
  "entities": [
    {
      "id": 7,
      "components": {
        "vernon:Name": {
          "value": "camera \"main\""
        },
        "vernon:ParentFromLocal": {
          "parent": 0,
          "transform": {
            "kind": "rigid",
            "rotation": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
            "uniform_scale": 0,
            "scale": [0, 0, 0],
            "linear": [[0, 0, 0], [0, 0, 0], [0, 0, 0]],
            "translation": [1, 2.5, -3]
          }
        },
        "vernon:CameraLens": {
          "vertical_fov": 0.75,
          "z_near": 0.1,
          "z_far": 1000
        }
      }
    },
    {
      "id": 9,
      "components": {
        "vernon:Name": {
          "value": "sun"
        },
        "vernon:OwnedBy": {
          "owner": 7
        },
        "vernon:Sunlight": {
          "radiance": [0.1, 0.5, 1]
        }
      }
    },
    {
      "id": 12,
      "components": {}
    }
  ]
}
)";

class SceneFileTest : public testing::Test {
protected:
    world::Entity create(world::StableId id) { return world_.create(id).expect("the id is unused"); }

    /// The camera and sun of `camera_and_sun`, with an entity tagged `Transient` that is not saved.
    void populate() {
        const world::Entity camera = create(7);
        world_.set(camera, world::Name{"camera \"main\""}).expect("alive");
        world_.set(camera, ParentFromLocal{world::Entity{}, translation(1.0, 2.5, -3.0)}).expect("alive");
        world_.set(camera, CameraLens{0.75, 0.1, 1000.0}).expect("alive");
        const world::Entity sun = create(9);
        world_.set(sun, Sunlight{Eigen::Vector3f(0.1F, 0.5F, 1.0F)}).expect("alive");
        world_.set(sun, world::OwnedBy{camera}).expect("alive");
        world_.set(sun, world::Name{"sun"}).expect("alive");
        create(12);
        const world::Entity helper = create(3);
        world_.set(helper, world::Transient{}).expect("alive");
        world_.set(helper, world::TimeControl{2.0, true}).expect("alive");
    }

    std::string loadError(std::string_view text) {
        world::World loaded;
        auto result = loadScene(loaded, text);
        EXPECT_FALSE(result);
        return result ? std::string() : result.unwrap_err();
    }

    world::World world_;
};

TEST_F(SceneFileTest, SavesEntitiesByIdWithComponentsInSchemaOrder) {
    populate();
    auto text = saveScene(world_);
    ASSERT_TRUE(text) << text.unwrap_err();
    EXPECT_EQ(text.unwrap(), camera_and_sun);
}

TEST_F(SceneFileTest, ALoadedSceneResavesTheSameBytes) {
    world::World loaded;
    auto read = loadScene(loaded, camera_and_sun);
    ASSERT_TRUE(read) << read.unwrap_err();
    EXPECT_EQ(loaded.size(), 3U);
    const world::Entity camera = *loaded.find(7);
    const world::Entity sun = *loaded.find(9);
    EXPECT_EQ(loaded.get<world::OwnedBy>(sun)->get().owner, camera);
    EXPECT_EQ(loaded.get<world::Name>(camera)->get().value, "camera \"main\"");
    EXPECT_EQ(loaded.get<Sunlight>(sun)->get().radiance.x(), 0.1F);
    EXPECT_TRUE(loaded.validate()) << loaded.validate().unwrap_err();

    auto resaved = saveScene(loaded);
    ASSERT_TRUE(resaved) << resaved.unwrap_err();
    EXPECT_EQ(resaved.unwrap(), camera_and_sun);
}

TEST_F(SceneFileTest, ALoadedHierarchyIsPlaced) {
    world_.addDerivation<TransformHierarchy>();
    auto read = loadScene(world_, camera_and_sun);
    ASSERT_TRUE(read) << read.unwrap_err();
    const auto placed = world_.get<WorldFromLocal>(*world_.find(7));
    ASSERT_TRUE(placed);
    EXPECT_EQ(toC(placed->get().transform).translation.y, 2.5);
}

TEST_F(SceneFileTest, ReferringToAnUnsavedEntityNamesBoth) {
    populate();
    world_.set(*world_.find(12), ParentFromLocal{*world_.find(3), translation(0.0, 0.0, 0.0)}).expect("alive");
    auto text = saveScene(world_);
    ASSERT_FALSE(text);
    EXPECT_EQ(text.unwrap_err(), "entity 12: vernon:ParentFromLocal.parent: refers to entity 3, which is not saved");
}

TEST_F(SceneFileTest, ANonFiniteNumberIsNotSaved) {
    populate();
    world_.set(*world_.find(7), CameraLens{0.75, 0.1, std::numeric_limits<f64>::infinity()}).expect("alive");
    auto text = saveScene(world_);
    ASSERT_FALSE(text);
    EXPECT_EQ(text.unwrap_err(), "entity 7: vernon:CameraLens.z_far: inf is not finite");
}

std::string replaced(std::string_view text, std::string_view from, std::string_view to) {
    std::string result(text);
    const usize at = result.find(from);
    EXPECT_NE(at, std::string::npos) << from;
    return result.replace(at, from.size(), to);
}

TEST_F(SceneFileTest, LoadErrorsNameTheEntityAndField) {
    EXPECT_EQ(loadError(replaced(camera_and_sun, "vernon:Sunlight", "vernon:Moonlight")),
              "entity 9: unknown component type \"vernon:Moonlight\"");
    EXPECT_EQ(loadError(replaced(camera_and_sun, "\"z_near\"", "\"near\"")),
              "entity 7: vernon:CameraLens: unknown field \"near\"");
    EXPECT_EQ(loadError(replaced(camera_and_sun, "\"uniform_scale\": 0,\n", "")),
              "entity 7: vernon:ParentFromLocal.transform: missing field \"uniform_scale\"");
    EXPECT_EQ(loadError(replaced(camera_and_sun, "\"owner\": 7", "\"owner\": 8")),
              "entity 9: vernon:OwnedBy.owner: refers to entity 8, which the file does not hold");
    EXPECT_EQ(loadError(replaced(camera_and_sun, "\"rigid\"", "\"twisted\"")),
              "entity 7: vernon:ParentFromLocal.transform.kind: expected one of \"rigid\", \"similarity\", "
              "\"vector_scale\", \"affine\"");
    EXPECT_EQ(loadError(replaced(camera_and_sun, "[0.1, 0.5, 1]", "[0.1, \"half\", 1]")),
              "entity 9: vernon:Sunlight.radiance[1]: expected a number");
    EXPECT_EQ(loadError(replaced(camera_and_sun, "\"id\": 12", "\"id\": 9")), "entities[2]: entity 9 appears twice");
    EXPECT_EQ(loadError(replaced(camera_and_sun, "\"version\": 1", "\"version\": 2")),
              "version 2 is not 1, the version this engine reads");
    EXPECT_TRUE(loadError("{\"format\": ").rfind("not JSON: ", 0) == 0);
}

TEST_F(SceneFileTest, AnInvalidTransformIsRefusedAsFromC) {
    const std::string error =
        loadError(replaced(camera_and_sun, "[[1, 0, 0], [0, 1, 0], [0, 0, 1]]", "[[2, 0, 0], [0, 1, 0], [0, 0, 1]]"));
    EXPECT_EQ(error.rfind("entity 7: vernon:ParentFromLocal.transform: ", 0), 0U) << error;
}

TEST_F(SceneFileTest, ACycleInAFileIsTheWorldsError) {
    const std::string cycle =
        replaced(replaced(camera_and_sun, "\"parent\": 0", "\"parent\": 12"), "\"id\": 12,\n      \"components\": {}",
                 "\"id\": 12,\n      \"components\": {\"vernon:OwnedBy\": {\"owner\": 9}}");
    const std::string closing = replaced(cycle, "\"vernon:Name\": {\n          \"value\": \"camera",
                                         "\"vernon:OwnedBy\": {\"owner\": 12}, \"vernon:Name\": {\n          "
                                         "\"value\": \"camera");
    const std::string error = loadError(closing);
    EXPECT_NE(error.find("vernon:OwnedBy"), std::string::npos) << error;
    EXPECT_NE(error.find("cycle"), std::string::npos) << error;
}

TEST_F(SceneFileTest, WhatATransientEntityOwnsIsNotSaved) {
    populate();
    const world::Entity owned = create(20);
    world_.set(owned, world::OwnedBy{*world_.find(3)}).expect("alive");
    const world::Entity deeper = create(21);
    world_.set(deeper, world::OwnedBy{owned}).expect("alive");
    auto text = saveScene(world_);
    ASSERT_TRUE(text) << text.unwrap_err();
    EXPECT_EQ(text.unwrap(), camera_and_sun);
    world_.set(*world_.find(12), ParentFromLocal{deeper, translation(0.0, 0.0, 0.0)}).expect("alive");
    auto referring = saveScene(world_);
    ASSERT_FALSE(referring);
    EXPECT_EQ(referring.unwrap_err(),
              "entity 12: vernon:ParentFromLocal.parent: refers to entity 21, which is not saved");
}

TEST_F(SceneFileTest, AProceduralMeshRecordLoadsWithItsGeometry) {
    const world::Entity drawn = create(5);
    const Mesh mesh =
        spawnProceduralMesh(world_, "cone", drawn, ProceduralMesh{MeshShape::Cone, {0.5F, 2.0F}}).unwrap();
    world_.set(drawn, MeshRenderer{mesh.entity(), {}}).expect("alive");
    auto text = saveScene(world_);
    ASSERT_TRUE(text) << text.unwrap_err();
    EXPECT_NE(text.unwrap().find("\"shape\": \"cone\""), std::string::npos) << text.unwrap();

    world::World loaded;
    auto read = loadScene(loaded, text.unwrap());
    ASSERT_TRUE(read) << read.unwrap_err();
    const world::Entity record = *loaded.find(*world_.id(mesh.entity()));
    ASSERT_TRUE(loaded.has<MeshResource>(record));
    const auto &loaded_bounds = Mesh::cast(loaded, record).unwrap().geometry().bounds;
    EXPECT_TRUE(loaded_bounds.minVertex().isApprox(mesh.geometry().bounds.minVertex()));
    EXPECT_TRUE(loaded_bounds.maxVertex().isApprox(mesh.geometry().bounds.maxVertex()));
    EXPECT_FLOAT_EQ(mesh.geometry().bounds.maxVertex().y(), 2.0F);
    EXPECT_EQ(saveScene(loaded).unwrap(), text.unwrap());

    EXPECT_EQ(loadError(replaced(text.unwrap(), "\"shape\": \"cone\"", "\"shape\": \"sphere\"")),
              utils::format("entity {}: vernon:ProceduralMesh: the shape takes 1 parameter, not 2",
                            *world_.id(mesh.entity())));
}

TEST_F(SceneFileTest, AMeshRecordWithoutASourceIsASaveError) {
    const world::Entity record = create(5);
    world_.set(record, MeshResource{}).expect("alive");
    auto text = saveScene(world_);
    ASSERT_FALSE(text);
    EXPECT_EQ(text.unwrap_err(), "entity 5: a mesh record without a ProceduralMesh has no source to save");
}

} // namespace
} // namespace vernon::api
