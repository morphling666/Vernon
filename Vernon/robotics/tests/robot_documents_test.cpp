#include "asset/asset_service.h"
#include "env.h"
#include "model/document_json.h"
#include "model/import/importer.h"
#include "model/model_asset_providers.h"
#include "model/prefab_cook.h"
#include "model/skeleton_document.h"
#include "physics/physics_assets.h"
#include "render/material/asset/material_provider.h"
#include "robotics/robot_assets.h"

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>

namespace vernon::robotics {
namespace {

/// Every builtin robot, split with each material named by its index.
std::vector<std::pair<std::string, RobotAssets>> builtinRobots() {
    std::vector<std::pair<std::string, RobotAssets>> robots;
    for (const char *source : {"mjcf/unitree_go2/go2.xml", "urdf/acrobot/Acrobot.urdf", "urdf/cartpole/cartpole.urdf",
                               "urdf/kneed_compass_gait/kneed_compass_gait.urdf", "urdf/littledog/LittleDog.urdf",
                               "urdf/glider/glider.urdf"}) {
        const std::filesystem::path path = vernon_base_dir + "assets/builtin/robotics/" + source;
        auto description = readRobot(path);
        EXPECT_TRUE(description) << source << ": " << description.unwrap_err();
        if (!description) {
            continue;
        }
        usize materials = 0;
        const RobotSources sources{[&](const ImportedMaterial &) -> Result<asset::AssetId, std::string> {
                                       return Ok(asset::AssetId("tests/materials/" + std::to_string(materials++)));
                                   },
                                   [](const std::filesystem::path &file) { return importFile(file); }};
        auto split = std::visit(
            [&](const auto &robot) { return splitRobot(robot, asset::AssetId("tests/robot"), {}, {}, sources); },
            description.unwrap());
        EXPECT_TRUE(split) << source << ": " << split.unwrap_err();
        if (split) {
            robots.emplace_back(source, std::move(split).unwrap());
        }
    }
    return robots;
}

TEST(RobotDocumentsTest, RobotSkeletonsRoundTripThroughTheirDocuments) {
    for (const auto &[source, robot] : builtinRobots()) {
        ASSERT_FALSE(robot.skeletons.empty()) << source;
        for (const auto &[id, skeleton] : robot.skeletons) {
            const nlohmann::json written = SkeletonDocument{id, skeleton}.json();
            auto parsed = SkeletonDocument::parse(written);
            ASSERT_TRUE(parsed) << source << ": " << parsed.unwrap_err();
            EXPECT_EQ(nlohmann::json(parsed.unwrap().json()), written) << source;
            const SkeletonAsset &loaded = parsed.unwrap().skeleton;
            ASSERT_EQ(loaded.bones.size(), skeleton.bones.size()) << source;
            for (usize bone = 0; bone < skeleton.bones.size(); ++bone) {
                EXPECT_TRUE(utils::matrix(loaded.bones[bone].parent_from_local)
                                .isApprox(utils::matrix(skeleton.bones[bone].parent_from_local), 1e-12))
                    << source << " " << skeleton.bones[bone].name;
                const SkeletonAsset::Joint &joint = loaded.joints[bone];
                const SkeletonAsset::Joint &want = skeleton.joints[bone];
                EXPECT_EQ(joint.name, want.name) << source;
                EXPECT_EQ(joint.type, want.type) << source << " " << want.name;
                EXPECT_TRUE(joint.axis.isApprox(want.axis)) << source << " " << want.name;
                EXPECT_EQ(joint.range.has_value(), want.range.has_value()) << source << " " << want.name;
                if (joint.range && want.range) {
                    EXPECT_EQ(joint.range->lower, want.range->lower);
                    EXPECT_EQ(joint.range->upper, want.range->upper);
                }
                EXPECT_EQ(joint.damping, want.damping);
                EXPECT_EQ(joint.frictionloss, want.frictionloss);
                EXPECT_EQ(joint.stiffness, want.stiffness);
                EXPECT_EQ(joint.springref, want.springref);
                EXPECT_EQ(joint.armature, want.armature);
            }
            EXPECT_EQ(loaded.constraints.loops.size(), skeleton.constraints.loops.size()) << source;
            EXPECT_EQ(loaded.constraints.tendons.size(), skeleton.constraints.tendons.size()) << source;
            EXPECT_EQ(loaded.constraints.couplings.size(), skeleton.constraints.couplings.size()) << source;
        }
    }
}

TEST(RobotDocumentsTest, RobotPrefabsRoundTripThroughTheirDocuments) {
    for (const auto &[source, robot] : builtinRobots()) {
        auto written = prefabJson(asset::AssetId("tests/robot"), robot.prefab);
        ASSERT_TRUE(written) << source << ": " << written.unwrap_err();
        auto parsed = PrefabDocument::parse(nlohmann::json(written.unwrap()));
        ASSERT_TRUE(parsed) << source << ": " << parsed.unwrap_err();
        const PrefabAsset &loaded = parsed.unwrap().prefab;
        auto rewritten = prefabJson(asset::AssetId("tests/robot"), loaded);
        ASSERT_TRUE(rewritten) << rewritten.unwrap_err();
        EXPECT_TRUE(document::sameDocument(nlohmann::json(written.unwrap()), rewritten.unwrap())) << source;
        EXPECT_EQ(loaded.nodes.size(), robot.prefab.nodes.size()) << source;
        EXPECT_EQ(loaded.collisions.size(), robot.prefab.collisions.size()) << source;
        EXPECT_EQ(loaded.bodies.size(), robot.prefab.bodies.size()) << source;
        EXPECT_EQ(loaded.actuators.size(), robot.prefab.actuators.size()) << source;
        EXPECT_EQ(loaded.skeletons.size(), robot.prefab.skeletons.size()) << source;
        for (usize index = 0; index < loaded.collisions.size(); ++index) {
            EXPECT_EQ(loaded.collisions[index].filter.groups, robot.prefab.collisions[index].filter.groups);
            EXPECT_EQ(loaded.collisions[index].filter.mask, robot.prefab.collisions[index].filter.mask);
        }
    }
}

TEST(RobotDocumentsTest, ColliderRecipesCookToTheCollidersTheRobotBuildComputes) {
    usize all_made_of_meshes = 0;
    for (const auto &[source, robot] : builtinRobots()) {
        ASSERT_EQ(robot.collider_recipes.size(), robot.colliders.size()) << source;
        const MeshSurfaces surfaces = [&](const asset::AssetId &mesh) -> Result<geometry::SurfaceMesh, std::string> {
            for (const auto &[id, part] : robot.collision_meshes) {
                if (id.string() == mesh.string()) {
                    return Ok(part.mesh);
                }
            }
            return Err("no collision mesh " + mesh.string());
        };
        usize made_of_meshes = 0;
        for (usize index = 0; index < robot.colliders.size(); ++index) {
            const auto &[id, recipe] = robot.collider_recipes[index];
            ASSERT_EQ(id.string(), robot.colliders[index].first.string());
            for (const ColliderRecipe::Shape &shape : recipe.shapes) {
                made_of_meshes += std::holds_alternative<MeshShape>(shape.shape) ? 1 : 0;
            }
            auto cooked = cookCollider(recipe, surfaces);
            ASSERT_TRUE(cooked) << source << " " << id.string() << ": " << cooked.unwrap_err();
            BinarySerializer want;
            BinarySerializer got;
            encode(want, robot.colliders[index].second).expect("encodes");
            encode(got, cooked.unwrap()).expect("encodes");
            EXPECT_EQ(got.str(), want.str()) << source << " " << id.string();
            // A recipe has a document form, so import can write every collider a robot has.
            EXPECT_TRUE(colliderJson(recipe)) << source << " " << id.string();
        }
        all_made_of_meshes += made_of_meshes;
    }
    EXPECT_GT(all_made_of_meshes, 0U) << "some builtin robot collides with a mesh";
}

class RobotImportTest : public ::testing::Test {
protected:
    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/"};
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
        folder_ =
            std::filesystem::temp_directory_path() /
            ("vernon_robot_import_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    }
    void TearDown() override {
        asset::AssetService::destroy();
        std::filesystem::remove_all(folder_);
    }

    std::filesystem::path folder_;
};

TEST_F(RobotImportTest, RobotsImportWithInlineCollidersAndBodies) {
    for (const char *source :
         {"mjcf/unitree_go2/go2.xml", "urdf/littledog/LittleDog.urdf", "urdf/acrobot/Acrobot.urdf"}) {
        SCOPED_TRACE(source);
        const std::filesystem::path path = vernon_base_dir + "assets/builtin/robotics/" + source;
        auto description = readRobot(path);
        ASSERT_TRUE(description) << description.unwrap_err();
        const std::filesystem::path folder = folder_ / std::filesystem::path(source).stem();
        auto imported = importRobot(
            description.unwrap(), asset::AssetId("robots/imported"), folder, {}, {},
            [](const std::filesystem::path &file) { return importFile(file); },
            ImportProvenance{path.filename().string(), 1, "robot", {}}, false);
        ASSERT_TRUE(imported) << imported.unwrap_err();
        auto prefab = PrefabDocument::read(folder / "imported.prefab.json");
        ASSERT_TRUE(prefab) << prefab.unwrap_err();
        // Every collider and body is inline, so the folder holds no cooked data.
        EXPECT_EQ(prefab.unwrap().colliders.size(), prefab.unwrap().prefab.collisions.size());
        EXPECT_EQ(prefab.unwrap().bodies.size(), prefab.unwrap().prefab.bodies.size());
        EXPECT_FALSE(prefab.unwrap().prefab.bodies.empty());
        for (const auto &[index, recipe] : prefab.unwrap().colliders) {
            for (const ColliderRecipe::Shape &shape : recipe.shapes) {
                if (const auto *made = std::get_if<MeshShape>(&shape.shape)) {
                    const std::string relative = made->mesh.string().substr(std::string("robots/imported/").size());
                    EXPECT_TRUE(std::filesystem::exists(folder / (relative + ".mesh.json"))) << relative;
                    EXPECT_TRUE(std::filesystem::exists(folder / (relative + ".vmesh"))) << relative;
                }
            }
        }
    }
}

} // namespace
} // namespace vernon::robotics
