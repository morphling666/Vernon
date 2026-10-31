#include "render/frame/instance_table.h"
#include "render/readback.h"
#include "testing/common.h"

#include <gtest/gtest.h>

#include <array>

namespace vernon::render {
namespace {

constexpr u32 float_texels = 2;
constexpr u32 uint_texels = 3;

class InstanceTableTest : public AppTestEnvironment {
protected:
    /// Row `row`'s float texel `texel` holds (row, texel, version, -1) and its integer texel `texel`
    /// row * 10 + texel + version * 10000.
    void writeRow(u32 row, u32 version = 0) {
        std::array<f32, float_texels * 4> floats{};
        for (u32 texel = 0; texel < float_texels; ++texel) {
            floats[(texel * 4) + 0] = static_cast<f32>(row);
            floats[(texel * 4) + 1] = static_cast<f32>(texel);
            floats[(texel * 4) + 2] = static_cast<f32>(version);
            floats[(texel * 4) + 3] = -1.0F;
        }
        std::array<u32, uint_texels> uints{};
        for (u32 texel = 0; texel < uint_texels; ++texel) {
            uints[texel] = (row * 10) + texel + (version * 10000);
        }
        table_.write(row, floats.data(), uints.data());
    }

    /// Checks that the textures hold `row` as `writeRow` wrote it, at the texels contexts.py's `Instances` reads.
    void expectRow(u32 row, u32 version = 0) const {
        auto floats = captureFloatTexels(table_.floats());
        ASSERT_TRUE(floats) << floats.unwrap_err();
        const auto line = static_cast<int>(row / InstanceTable::rows_per_line);
        const u32 first = row % InstanceTable::rows_per_line;
        for (u32 texel = 0; texel < float_texels; ++texel) {
            const auto value = floats.unwrap().at<cv::Vec4f>(line, static_cast<int>((first * float_texels) + texel));
            EXPECT_EQ(value,
                      cv::Vec4f(static_cast<f32>(row), static_cast<f32>(texel), static_cast<f32>(version), -1.0F))
                << row << " " << texel;
        }
        for (u32 texel = 0; texel < uint_texels; ++texel) {
            auto value = captureUIntTexel(table_.uints(), (first * uint_texels) + texel, static_cast<u32>(line));
            ASSERT_TRUE(value) << value.unwrap_err();
            EXPECT_EQ(value.unwrap(), (row * 10) + texel + (version * 10000)) << row << " " << texel;
        }
    }

    InstanceTable table_{float_texels, uint_texels};
};

TEST_F(InstanceTableTest, RowsWrapAtTheirLinesAndSurviveGrowth) {
    EXPECT_FALSE(table_.floats().valid());
    const u32 first = table_.allocate();
    writeRow(first);
    auto created = table_.flush();
    ASSERT_TRUE(created) << created.unwrap_err();
    EXPECT_TRUE(created.unwrap());
    EXPECT_EQ(table_.floats().descriptor().size[0], InstanceTable::rows_per_line * float_texels);
    EXPECT_EQ(table_.uints().descriptor().size[0], InstanceTable::rows_per_line * uint_texels);
    EXPECT_EQ(table_.floats().descriptor().size[1], 1U);
    expectRow(first);

    // A second line doubles the height: the new textures hold every row, including one rewritten since the last
    // flush.
    writeRow(first, 1);
    u32 last = first;
    for (u32 row = 1; row <= InstanceTable::rows_per_line; ++row) {
        last = table_.allocate();
        EXPECT_EQ(last, row);
    }
    writeRow(last);
    auto grown = table_.flush();
    ASSERT_TRUE(grown) << grown.unwrap_err();
    EXPECT_TRUE(grown.unwrap());
    EXPECT_EQ(table_.floats().descriptor().size[1], 2U);
    EXPECT_EQ(table_.uints().descriptor().size[1], 2U);
    expectRow(first, 1);
    expectRow(last);

    // Rewriting rows uploads their lines into the same textures.
    const u32 middle = InstanceTable::rows_per_line - 1;
    writeRow(middle);
    auto uploaded = table_.flush();
    ASSERT_TRUE(uploaded) << uploaded.unwrap_err();
    EXPECT_FALSE(uploaded.unwrap());
    expectRow(middle);
    expectRow(last);
    auto valid = table_.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

TEST_F(InstanceTableTest, ReleasedRowsAreReusedFirst) {
    for (u32 row = 0; row < 4; ++row) {
        EXPECT_EQ(table_.allocate(), row);
    }
    table_.release(1);
    table_.release(3);
    EXPECT_FALSE(table_.live(1));
    EXPECT_EQ(table_.liveRows(), 2U);
    auto valid = table_.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
    const u32 reused = table_.allocate();
    EXPECT_TRUE(reused == 1 || reused == 3);
    EXPECT_TRUE(table_.live(reused));
    EXPECT_EQ(table_.liveRows(), 3U);
    EXPECT_EQ(table_.allocate() + reused, 4U);
    EXPECT_EQ(table_.allocate(), 4U);
    valid = table_.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

} // namespace
} // namespace vernon::render
