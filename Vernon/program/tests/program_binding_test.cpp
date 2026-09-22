#include "program/core/program_binding.h"

#include <gtest/gtest.h>

#include <limits>

namespace vernon::program {
namespace {

TEST(ProgramBindingInvariantTest, RejectsDuplicateReflectedSlots) {
    std::vector<ProgramParameter> parameters = {
        {2, "first", VERNON_PROGRAM_TENSOR, VERNON_DATA_F32, VERNON_ACCESS_READ, {}, std::nullopt},
        {2, "second", VERNON_PROGRAM_TENSOR, VERNON_DATA_F32, VERNON_ACCESS_READ, {}, std::nullopt},
    };
    EXPECT_FALSE(binding_detail::validateParameterSlots(parameters));
    parameters[1].slot = 5;
    EXPECT_TRUE(binding_detail::validateParameterSlots(parameters));
    parameters[1].slot = std::numeric_limits<u32>::max();
    EXPECT_FALSE(binding_detail::validateParameterSlots(parameters));
}

TEST(ProgramVariantTest, RejectsDuplicateAndNonFiniteSpecializations) {
    ProgramVariant variant;
    EXPECT_TRUE(variant.set("FEATURE", true));
    EXPECT_FALSE(variant.set("FEATURE", false));
    EXPECT_FALSE(variant.set("SCALE", std::numeric_limits<float>::infinity()));
}

} // namespace
} // namespace vernon::program
