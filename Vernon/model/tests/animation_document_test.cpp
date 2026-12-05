#include "env.h"
#include "model/animation_document.h"
#include "model/import/importer.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

void expectSameChannels(const std::vector<AnimationAsset::Channel> &actual,
                        const std::vector<AnimationAsset::Channel> &expected) {
    ASSERT_EQ(actual.size(), expected.size());
    for (usize index = 0; index < expected.size(); ++index) {
        const KeyFrame &keys = actual[index].key_frame;
        const KeyFrame &want = expected[index].key_frame;
        EXPECT_EQ(actual[index].joint, expected[index].joint);
        EXPECT_EQ(keys.interpolation, want.interpolation);
        EXPECT_EQ(keys.channel, want.channel);
        EXPECT_EQ(keys.timeStamp, want.timeStamp);
        EXPECT_EQ(keys.transform, want.transform);
        EXPECT_EQ(keys.in_tangent, want.in_tangent);
        EXPECT_EQ(keys.out_tangent, want.out_tangent);
    }
}

SourceAnimation roundTrip(const SourceAnimation &source) {
    auto bytes = encodeSourceBytes(source);
    EXPECT_TRUE(bytes) << bytes.unwrap_err();
    auto decoded = decodeSourceBytes<SourceAnimation>(bytes ? bytes.unwrap() : std::string());
    EXPECT_TRUE(decoded) << decoded.unwrap_err();
    return decoded ? std::move(decoded).unwrap() : SourceAnimation{};
}

TEST(AnimationDocumentTest, ImportedClipsRoundTrip) {
    auto scene = importFile(vernon_base_dir + "assets/tests/models/gltf/simple_skin/scene.gltf");
    ASSERT_TRUE(scene) << scene.unwrap_err();
    auto split = splitScene(scene.unwrap(), asset::AssetId("tests/models/skin"),
                            std::vector<asset::AssetId>(scene.unwrap().materials.size(), asset::AssetId("tests/m")));
    ASSERT_TRUE(split) << split.unwrap_err();
    ASSERT_FALSE(split.unwrap().animations.empty());
    for (const auto &[id, animation] : split.unwrap().animations) {
        const SourceAnimation decoded = roundTrip({animation.channels});
        expectSameChannels(decoded.channels, animation.channels);
        const AnimationDocument document{id, animation.name, "clip.vanimation"};
        auto cooked = cookAnimation(document, decoded);
        ASSERT_TRUE(cooked) << cooked.unwrap_err();
        EXPECT_EQ(cooked.unwrap().name, animation.name);
    }
}

TEST(AnimationDocumentTest, CubicSplinesKeepTheirTangents) {
    AnimationAsset::Channel channel;
    channel.joint = "hand";
    channel.key_frame.interpolation = InterpolationType::CubicSpline;
    channel.key_frame.channel = TransformChannel::Rotation;
    channel.key_frame.timeStamp = {0.0F, 0.5F};
    channel.key_frame.transform = {Eigen::Vector4f(0, 0, 0, 1), Eigen::Vector4f(0, 0.7071068F, 0, 0.7071068F)};
    channel.key_frame.in_tangent = {Eigen::Vector4f::Zero(), Eigen::Vector4f(0, 0.1F, 0, 0)};
    channel.key_frame.out_tangent = {Eigen::Vector4f(0, 0.2F, 0, 0), Eigen::Vector4f::Zero()};
    const SourceAnimation source{{channel}};
    expectSameChannels(roundTrip(source).channels, source.channels);

    SourceAnimation wrong = source;
    wrong.channels[0].key_frame.transform.pop_back();
    EXPECT_FALSE(encodeSourceBytes(wrong));
    wrong = source;
    wrong.channels[0].joint.clear();
    EXPECT_FALSE(encodeSourceBytes(wrong));
}

TEST(AnimationDocumentTest, ParsesAndWritesItsKeys) {
    const nlohmann::json json = {{"schema_version", 1},
                                 {"type", "animation"},
                                 {"id", "tests/animations/wave"},
                                 {"name", "wave"},
                                 {"source", "wave.vanimation"}};
    auto parsed = AnimationDocument::parse(json);
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    EXPECT_EQ(parsed.unwrap().name, "wave");
    EXPECT_EQ(nlohmann::json(parsed.unwrap().json()), json);
    for (const char *source : {"wave.vmesh", "../wave.vanimation", "/wave.vanimation"}) {
        nlohmann::json copy = json;
        copy["source"] = source;
        EXPECT_FALSE(AnimationDocument::parse(copy)) << source;
    }
    nlohmann::json extra = json;
    extra["loop"] = true;
    EXPECT_FALSE(AnimationDocument::parse(extra));
}

} // namespace
} // namespace vernon
