#include "env.h"
#include "model/document_json.h"
#include "model/import/importer.h"
#include "model/prefab_cook.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

std::string describePlace(const PrefabAsset::Place &place) {
    if (const auto *node = std::get_if<usize>(&place)) {
        return "node " + std::to_string(*node);
    }
    const auto &bone = std::get<PrefabAsset::Bone>(place);
    return "bone " + std::to_string(bone.skeleton) + "/" + bone.bone;
}

std::string describeParent(const PrefabAsset::Parent &parent) {
    if (std::holds_alternative<std::monostate>(parent)) {
        return "prefab";
    }
    if (const auto *node = std::get_if<usize>(&parent)) {
        return describePlace(*node);
    }
    return describePlace(std::get<PrefabAsset::Bone>(parent));
}

/// Everything a prefab holds but its transforms, which `expectSame` compares numerically.
void expectSame(const PrefabAsset &actual, const PrefabAsset &expected) {
    ASSERT_EQ(actual.nodes.size(), expected.nodes.size());
    for (usize index = 0; index < expected.nodes.size(); ++index) {
        const PrefabAsset::Node &node = actual.nodes[index];
        const PrefabAsset::Node &want = expected.nodes[index];
        EXPECT_EQ(node.name, want.name);
        EXPECT_EQ(describeParent(node.parent), describeParent(want.parent)) << want.name;
        EXPECT_EQ(node.parent_from_local.index(), want.parent_from_local.index()) << want.name;
        EXPECT_TRUE(utils::matrix(node.parent_from_local).isApprox(utils::matrix(want.parent_from_local), 1e-12))
            << want.name;
        ASSERT_EQ(node.renderers.size(), want.renderers.size()) << want.name;
        for (usize renderer = 0; renderer < want.renderers.size(); ++renderer) {
            EXPECT_EQ(node.renderers[renderer].name, want.renderers[renderer].name);
            EXPECT_EQ(node.renderers[renderer].mesh.string(), want.renderers[renderer].mesh.string());
            EXPECT_EQ(node.renderers[renderer].materials.size(), want.renderers[renderer].materials.size());
            EXPECT_EQ(node.renderers[renderer].skeleton.value_or(99), want.renderers[renderer].skeleton.value_or(99));
        }
    }
    ASSERT_EQ(actual.skeletons.size(), expected.skeletons.size());
    for (usize index = 0; index < expected.skeletons.size(); ++index) {
        EXPECT_EQ(actual.skeletons[index].skeleton.string(), expected.skeletons[index].skeleton.string());
        EXPECT_EQ(actual.skeletons[index].node.value_or(99), expected.skeletons[index].node.value_or(99));
        EXPECT_EQ(actual.skeletons[index].self_collision, expected.skeletons[index].self_collision);
    }
    EXPECT_EQ(actual.animations.size(), expected.animations.size());
    ASSERT_EQ(actual.collisions.size(), expected.collisions.size());
    for (usize index = 0; index < expected.collisions.size(); ++index) {
        const PrefabAsset::Collision &collision = actual.collisions[index];
        EXPECT_EQ(collision.name, expected.collisions[index].name);
        EXPECT_EQ(describePlace(collision.at), describePlace(expected.collisions[index].at));
        EXPECT_EQ(collision.collider.string(), expected.collisions[index].collider.string());
        EXPECT_EQ(collision.filter.groups, expected.collisions[index].filter.groups);
        EXPECT_EQ(collision.filter.mask, expected.collisions[index].filter.mask);
    }
    ASSERT_EQ(actual.bodies.size(), expected.bodies.size());
    for (usize index = 0; index < expected.bodies.size(); ++index) {
        EXPECT_EQ(describePlace(actual.bodies[index].at), describePlace(expected.bodies[index].at));
        EXPECT_EQ(actual.bodies[index].body.has_value(), expected.bodies[index].body.has_value());
    }
    ASSERT_EQ(actual.actuators.size(), expected.actuators.size());
    for (usize index = 0; index < expected.actuators.size(); ++index) {
        const PrefabAsset::Actuator &actuator = actual.actuators[index];
        const PrefabAsset::Actuator &want = expected.actuators[index];
        EXPECT_EQ(actuator.name, want.name);
        EXPECT_EQ(actuator.skeleton, want.skeleton);
        EXPECT_EQ(actuator.joint, want.joint);
        EXPECT_EQ(actuator.motor.string(), want.motor.string());
        EXPECT_EQ(actuator.gear, want.gear);
        EXPECT_EQ(actuator.control_range.has_value(), want.control_range.has_value());
    }
    EXPECT_EQ(actual.attachments.size(), expected.attachments.size());
    EXPECT_EQ(actual.continua.size(), expected.continua.size());
}

/// `prefab` written and read back, which must write the same document again.
PrefabAsset roundTrip(const PrefabAsset &prefab) {
    auto written = prefabJson(asset::AssetId("tests/prefab"), prefab);
    EXPECT_TRUE(written) << written.unwrap_err();
    if (!written) {
        return {};
    }
    auto parsed = PrefabDocument::parse(nlohmann::json(written.unwrap()));
    EXPECT_TRUE(parsed) << parsed.unwrap_err() << "\n" << written.unwrap().dump(2);
    if (!parsed) {
        return {};
    }
    auto rewritten = prefabJson(asset::AssetId("tests/prefab"), parsed.unwrap().prefab);
    // The same document up to conversion noise, whose last digits differ by platform (`document::keepAuthored`).
    EXPECT_TRUE(rewritten && document::sameDocument(nlohmann::json(written.unwrap()), rewritten.unwrap()))
        << "written:\n"
        << written.unwrap().dump(2) << "\nrewritten:\n"
        << (rewritten ? rewritten.unwrap().dump(2) : rewritten.unwrap_err());
    return std::move(parsed).unwrap().prefab;
}

TEST(PrefabDocumentTest, ImportedModelsRoundTrip) {
    for (const char *model :
         {"assets/tests/models/gltf/simple_skin/scene.gltf", "assets/tests/models/gltf/cube/cube2.gltf",
          "assets/builtin/models/obj/marry/Marry.obj"}) {
        auto scene = importFile(vernon_base_dir + model);
        ASSERT_TRUE(scene) << scene.unwrap_err();
        auto split =
            splitScene(scene.unwrap(), asset::AssetId("tests/models/model"),
                       std::vector<asset::AssetId>(scene.unwrap().materials.size(), asset::AssetId("tests/m")));
        ASSERT_TRUE(split) << split.unwrap_err();
        const PrefabAsset &prefab = split.unwrap().prefab;
        SCOPED_TRACE(model);
        expectSame(roundTrip(prefab), prefab);
    }
}

PrefabAsset rig() {
    PrefabAsset prefab;
    prefab.skeletons = {{asset::AssetId("tests/skeletons/leg"), none, true},
                        {asset::AssetId("tests/skeletons/arm"), 0, false}};
    prefab.animations = {asset::AssetId("tests/animations/walk")};
    prefab.nodes.push_back({"root", std::monostate{}, utils::RigidTransform<f64, 3>(), {}});
    prefab.nodes.push_back(
        {"scaled",
         usize{0},
         utils::SimilarityTransform<f64, 3>::from(utils::Rotation<f64, 3>(), 0.01, Eigen::Vector3d(0, 1, 0)).unwrap(),
         {{"body", asset::AssetId("tests/meshes/body"), {{1, asset::AssetId("tests/materials/skin")}}, 0}}});
    prefab.nodes.push_back({"hand_item", PrefabAsset::Bone{1, "hand"}, utils::RigidTransform<f64, 3>(), {}});
    physics::CollisionFilter filter;
    filter.groups = 2;
    filter.mask = 5;
    prefab.collisions = {{"thigh", PrefabAsset::Bone{0, "thigh"}, asset::AssetId("tests/colliders/thigh"), filter},
                         {"root", usize{0}, asset::AssetId("tests/colliders/root"), {}}};
    prefab.bodies = {{PrefabAsset::Bone{0, "thigh"}, asset::AssetId("tests/bodies/thigh")}, {usize{2}, none}};
    prefab.actuators = {{"knee", 0, "knee_joint", asset::AssetId("tests/motors/knee"), 2.0, physics::Interval{-1, 1}},
                        {"wrist", 1, "wrist_joint", asset::AssetId("tests/motors/wrist"), 1.0, none}};
    return prefab;
}

TEST(PrefabDocumentTest, SkeletonsBonesAndActuatorsRoundTrip) {
    const PrefabAsset prefab = rig();
    ASSERT_TRUE(prefab.validate()) << prefab.validate().unwrap_err();
    expectSame(roundTrip(prefab), prefab);
    const nlohmann::json written = prefabJson(asset::AssetId("tests/prefab"), prefab).expect("writes");
    // The first skeleton is the default, so only bones of others name theirs.
    EXPECT_FALSE(written.at("collisions")[0].contains("skeleton"));
    EXPECT_EQ(written.at("nodes")[2].at("skeleton"), 1);
    EXPECT_EQ(written.at("nodes")[1].at("scale"), 0.01);
}

TEST(PrefabDocumentTest, SharedAndEmptyNamesAreReferredToByIndex) {
    PrefabAsset twins = rig();
    twins.nodes[1].name = "";
    twins.nodes[2].name = "root";
    twins.bodies[1].at = usize{2};
    const nlohmann::json written = prefabJson(asset::AssetId("tests/prefab"), twins).expect("writes");
    EXPECT_EQ(written.at("nodes")[1].at("parent"), 0);
    EXPECT_EQ(written.at("bodies")[1].at("node"), 2);
    expectSame(roundTrip(twins), twins);
    nlohmann::json by_name = written;
    by_name["bodies"][1]["node"] = "root";
    EXPECT_FALSE(PrefabDocument::parse(by_name));
}

TEST(PrefabDocumentTest, RejectsWhatNamesCannotReach) {

    const nlohmann::json json = prefabJson(asset::AssetId("tests/prefab"), rig()).expect("writes");
    const auto rejects = [&](const std::function<void(nlohmann::json &)> &edit) {
        nlohmann::json copy = json;
        edit(copy);
        return !PrefabDocument::parse(copy);
    };
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["nodes"][2]["skeleton"] = 7; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["nodes"][2]["parent"] = "root"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["collisions"][1]["skeleton"] = 1; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["bodies"][1].erase("node"); }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["skeletons"][1]["node"] = "nowhere"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["actuators"][0]["control_range"] = {1, -1}; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["nodes"][1]["renderers"][0]["skeleton"] = 2; }));
}

TEST(PrefabDocumentTest, SavingKeepsWhatConversionAloneChanged) {
    const nlohmann::json authored = {{"translation", {0.1, 0.2, 0.3}},
                                     {"rotation", {0.707106781186548, 0.0, 0.707106781186548, 0.0}},
                                     {"name", "arm"}};
    // A regenerated rotation's last digits wander; an edit moves the translation and adds a key.
    nlohmann::ordered_json written = {{"translation", {0.1, 0.25, 0.3}},
                                      {"rotation", {0.70710678118654746, 0.0, 0.70710678118654757, 0.0}},
                                      {"name", "arm"},
                                      {"scale", 2.0}};
    const nlohmann::json saved(document::keepAuthored(authored, written));
    EXPECT_EQ(saved.at("rotation"), authored.at("rotation"));
    EXPECT_EQ(saved.at("translation"), nlohmann::json::parse("[0.1, 0.25, 0.3]"));
    EXPECT_EQ(saved.at("scale").get<f64>(), 2.0);
    EXPECT_FALSE(document::sameDocument(authored, written));
    written.erase("scale");
    written["translation"][1] = 0.2;
    EXPECT_TRUE(document::sameDocument(authored, written));
}

} // namespace
} // namespace vernon
