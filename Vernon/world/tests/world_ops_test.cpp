#include "world_ops.h"

#include <gtest/gtest.h>

#include <random>
#include <vector>

namespace vernon::world {
namespace {

TEST(WorldOpsTest, RandomOperationSequencesAgreeWithTheModel) {
    for (u32 seed = 0; seed < 64; ++seed) {
        std::mt19937 random(seed);
        std::uniform_int_distribution<u32> byte(0, 255);
        std::vector<u8> data(2048);
        for (u8 &value : data) {
            value = static_cast<u8>(byte(random));
        }
        testing::WorldOpRunner runner;
        auto result = runner.run(data.data(), data.size());
        ASSERT_TRUE(result) << "seed " << seed << ": " << result.unwrap_err();
    }
}

} // namespace
} // namespace vernon::world
