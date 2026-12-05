#include "env.h"
#include "model/import/gltf.h"
#include "model/import/gltf_import.h"
#include <cstring>
#include <gtest/gtest.h>

using namespace vernon;

// NOLINTBEGIN(readability-magic-numbers)

namespace {

// One node whose translation `outputs` animate at `times`, every number in one buffer.
GLTFData animatedNode(InterpolationType interpolation, const std::vector<f32> &times, const std::vector<f32> &outputs) {
    GLTFData data;
    data.gltfScene.push_back({"scene", {0}});
    GLTFNode node;
    node.name = "mover";
    data.gltfNode.push_back(node);

    const usize times_bytes = times.size() * sizeof(f32);
    std::vector<u8> bytes(times_bytes + outputs.size() * sizeof(f32));
    std::memcpy(bytes.data(), times.data(), times_bytes);
    std::memcpy(bytes.data() + times_bytes, outputs.data(), outputs.size() * sizeof(f32));
    data.gltfBufferData.push_back(std::move(bytes));
    data.gltfBufferView.push_back({0, times_bytes, 0});
    data.gltfBufferView.push_back({0, outputs.size() * sizeof(f32), times_bytes});

    GLTFAccessor input;
    input.bufferView = 0;
    input.componentType = FLOAT;
    input.count = static_cast<int>(times.size());
    input.type = SCALAR;
    GLTFAccessor output = input;
    output.bufferView = 1;
    output.count = static_cast<int>(outputs.size() / 3);
    output.type = VEC3;
    data.gltfAccessor = {input, output};

    GLTFAnimation animation;
    animation.name = "move";
    animation.samplers.push_back({0, interpolation, 1});
    animation.channels.push_back({0, 0, "translation"});
    data.gltfAnimation.push_back(animation);
    return data;
}

} // namespace

TEST(GLTFTest, GLTFLoad) {
    auto parsed = GLTFParser::parse(vernon_base_dir + "assets/builtin/models/gltf/cave/cave.gltf");
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    EXPECT_FALSE(parsed.unwrap().gltfNode.empty());
}

TEST(GLTFTest, AMissingFileIsAnError) {
    auto parsed = GLTFParser::parse(vernon_base_dir + "assets/tests/models/gltf/missing.gltf");
    ASSERT_FALSE(parsed);
    EXPECT_NE(parsed.unwrap_err().find("cannot open"), std::string::npos) << parsed.unwrap_err();
}

TEST(GLTFTest, CubicSplineOutputsHoldATangentValueTangentTriplePerKey) {
    const GLTFData data = animatedNode(InterpolationType::CubicSpline, {0.0F, 1.0F},
                                       {1, 1, 1, 0, 0, 0, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 5});
    auto imported = GLTFImporter(data).import();
    ASSERT_TRUE(imported) << imported.unwrap_err();
    const ImportedScene &scene = imported.unwrap();
    ASSERT_EQ(scene.clips.size(), 1U);
    ASSERT_EQ(scene.clips[0].channels.size(), 1U);
    const KeyFrame &key_frame = scene.clips[0].channels[0].key_frame;
    const auto filled = [](float value) { return Eigen::VectorXf(Eigen::Vector3f::Constant(value)); };
    EXPECT_EQ(key_frame.in_tangent, (std::vector<Eigen::VectorXf>{filled(1), filled(3)}));
    EXPECT_EQ(key_frame.transform, (std::vector<Eigen::VectorXf>{filled(0), filled(4)}));
    EXPECT_EQ(key_frame.out_tangent, (std::vector<Eigen::VectorXf>{filled(2), filled(5)}));
}

TEST(GLTFTest, RejectsClipsWhoseKeysDisagree) {
    EXPECT_FALSE(
        GLTFImporter(animatedNode(InterpolationType::Linear, {0.0F, 1.0F}, {0, 0, 0, 1, 1, 1, 2, 2, 2})).import());
    EXPECT_FALSE(GLTFImporter(animatedNode(InterpolationType::CubicSpline, {0.0F, 1.0F}, {0, 0, 0, 1, 1, 1})).import());
    EXPECT_FALSE(GLTFImporter(animatedNode(InterpolationType::Linear, {1.0F, 1.0F}, {0, 0, 0, 1, 1, 1})).import());
    EXPECT_TRUE(GLTFImporter(animatedNode(InterpolationType::Linear, {0.0F, 1.0F}, {0, 0, 0, 1, 1, 1})).import());
}

// NOLINTEND(readability-magic-numbers)
