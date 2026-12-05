#include "env.h"
#include "model/document_json.h"
#include "model/import/importer.h"
#include "model/skeleton_document.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

SpaceTransform rigid(const Eigen::Vector3d &translation, f64 angle = 0.0) {
    const auto rotation = utils::Rotation<f64, 3>::from(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()).matrix());
    return utils::RigidTransform<f64, 3>::from(rotation.unwrap(), translation).unwrap();
}

/// A base, a hip turning about x within limits, and a scaled knee, with a loop, a tendon and a coupling.
SkeletonAsset leg() {
    SkeletonAsset skeleton;
    skeleton.bones = {{"base", none, rigid({0.0, 0.0, 0.4})},
                      {"thigh", 0, rigid({0.1, 0.0, 0.0}, 0.3)},
                      {"shin", 1,
                       utils::VectorScaleTransform<f64, 3>::from(utils::Rotation<f64, 3>(), Eigen::Vector3d(1, 1, 2),
                                                                 Eigen::Vector3d(0, 0, -0.2))
                           .unwrap()}};
    SkeletonAsset::Joint base;
    base.name = "base";
    base.type = JointType::Free;
    SkeletonAsset::Joint hip;
    hip.name = "hip_joint";
    hip.type = JointType::Revolute;
    hip.axis = Eigen::Vector3d::UnitX();
    hip.range = physics::Interval{-1.0, 1.5};
    hip.damping = 0.5;
    hip.armature = 0.01;
    SkeletonAsset::Joint knee;
    knee.name = "knee_joint";
    knee.type = JointType::Revolute;
    knee.axis = Eigen::Vector3d::UnitY();
    skeleton.joints = {base, hip, knee};
    physics::LoopConstraint loop;
    loop.kind = physics::LoopConstraint::Kind::Weld;
    loop.link_a = "shin";
    loop.frame_a =
        rigid({0.0, 0.0, -0.1}).index() == 0 ? std::get<0>(rigid({0.0, 0.0, -0.1})) : physics::kinematics::JointPose();
    loop.softness = physics::SoftConstraint{};
    skeleton.constraints.loops.push_back(loop);
    physics::FixedTendon tendon;
    tendon.name = "hamstring";
    tendon.joints = {{"hip_joint", 1.0}, {"knee_joint", -0.5}};
    tendon.range = physics::Interval{-0.2, 0.2};
    tendon.stiffness = 10.0;
    skeleton.constraints.tendons.push_back(tendon);
    physics::Coupling coupling;
    coupling.first = "knee_joint";
    coupling.second = "hip_joint";
    coupling.polynomial = {0.0, 0.5, 0.0, 0.0, 0.0};
    skeleton.constraints.couplings.push_back(coupling);
    return skeleton;
}

void expectSame(const SkeletonAsset &actual, const SkeletonAsset &expected) {
    ASSERT_EQ(actual.bones.size(), expected.bones.size());
    for (usize index = 0; index < expected.bones.size(); ++index) {
        const SkeletonAsset::Bone &bone = actual.bones[index];
        EXPECT_EQ(bone.name, expected.bones[index].name);
        EXPECT_EQ(bone.parent.value_or(index), expected.bones[index].parent.value_or(index)) << bone.name;
        EXPECT_EQ(bone.parent_from_local.index(), expected.bones[index].parent_from_local.index()) << bone.name;
        EXPECT_TRUE(
            utils::matrix(bone.parent_from_local).isApprox(utils::matrix(expected.bones[index].parent_from_local)))
            << bone.name;
        const SkeletonAsset::Joint &joint = actual.joints[index];
        const SkeletonAsset::Joint &want = expected.joints[index];
        EXPECT_EQ(joint.name, want.name);
        EXPECT_EQ(joint.type, want.type) << joint.name;
        EXPECT_TRUE(joint.axis.isApprox(want.axis)) << joint.name;
        EXPECT_EQ(joint.range.has_value(), want.range.has_value()) << joint.name;
        EXPECT_EQ(joint.damping, want.damping) << joint.name;
        EXPECT_EQ(joint.armature, want.armature) << joint.name;
    }
    EXPECT_EQ(actual.constraints.loops.size(), expected.constraints.loops.size());
    EXPECT_EQ(actual.constraints.tendons.size(), expected.constraints.tendons.size());
    EXPECT_EQ(actual.constraints.couplings.size(), expected.constraints.couplings.size());
}

SkeletonAsset roundTrip(const SkeletonAsset &skeleton) {
    const SkeletonDocument document{asset::AssetId("tests/skeletons/leg"), skeleton};
    const nlohmann::json written = document.json();
    auto parsed = SkeletonDocument::parse(written);
    EXPECT_TRUE(parsed) << parsed.unwrap_err() << "\n" << written.dump(2);
    if (!parsed) {
        return {};
    }
    // Writing what was read writes the same document, up to conversion noise (`document::keepAuthored`).
    EXPECT_TRUE(document::sameDocument(written, parsed.unwrap().json()));
    return std::move(parsed).unwrap().skeleton;
}

TEST(SkeletonDocumentTest, RobotSkeletonsRoundTrip) {
    const SkeletonAsset skeleton = leg();
    ASSERT_TRUE(skeleton.validate()) << skeleton.validate().unwrap_err();
    const SkeletonAsset loaded = roundTrip(skeleton);
    expectSame(loaded, skeleton);
    ASSERT_EQ(loaded.constraints.tendons.size(), 1U);
    EXPECT_EQ(loaded.constraints.tendons[0].joints, skeleton.constraints.tendons[0].joints);
    ASSERT_EQ(loaded.constraints.couplings.size(), 1U);
    EXPECT_EQ(loaded.constraints.couplings[0].polynomial, skeleton.constraints.couplings[0].polynomial);
    EXPECT_EQ(loaded.constraints.couplings[0].second.value_or(""), "hip_joint");
    ASSERT_EQ(loaded.constraints.loops.size(), 1U);
    EXPECT_TRUE(loaded.constraints.loops[0].softness.has_value());
}

TEST(SkeletonDocumentTest, ImportedSkeletonsWriteOnlyTheirBones) {
    auto scene = importFile(vernon_base_dir + "assets/tests/models/gltf/simple_skin/scene.gltf");
    ASSERT_TRUE(scene) << scene.unwrap_err();
    auto split = splitScene(scene.unwrap(), asset::AssetId("tests/models/skin"),
                            std::vector<asset::AssetId>(scene.unwrap().materials.size(), asset::AssetId("tests/m")));
    ASSERT_TRUE(split) << split.unwrap_err();
    ASSERT_FALSE(split.unwrap().skeletons.empty());
    for (const auto &[id, skeleton] : split.unwrap().skeletons) {
        const nlohmann::json written = SkeletonDocument{id, skeleton}.json();
        for (const nlohmann::json &bone : written.at("bones")) {
            // Affine joints named after their bones, as import makes them, are left out.
            EXPECT_FALSE(bone.contains("joint")) << bone.dump();
        }
        expectSame(roundTrip(skeleton), skeleton);
    }
}

TEST(SkeletonDocumentTest, RejectsWhatItDoesNotDescribe) {
    nlohmann::json json = SkeletonDocument{asset::AssetId("tests/skeletons/leg"), leg()}.json();
    const auto rejects = [&](const std::function<void(nlohmann::json &)> &edit) {
        nlohmann::json copy = json;
        edit(copy);
        return !SkeletonDocument::parse(copy);
    };
    EXPECT_TRUE(SkeletonDocument::parse(json));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["bones"][0]["parent"] = "shin"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["bones"][2]["name"] = "base"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["bones"][1]["joint"]["type"] = "hinge"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["bones"][1]["joint"]["range"] = {2.0, 1.0}; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["bones"][1]["linear"] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["bones"][1]["scale"] = -1.0; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["loops"][0]["kind"] = "hinge"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["loops"][0]["softness"]["solimp"] = {2, 2, 0, 0.5, 2}; }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["tendons"][0]["joints"][0].erase("coefficient"); }));
    EXPECT_TRUE(rejects([](nlohmann::json &copy) { copy["meshes"] = nlohmann::json::array(); }));
}

} // namespace
} // namespace vernon
