#include "render/frame/atmosphere.h"

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <vector>

namespace vernon::render {
namespace {

/// The integral of the ozone tent from its lower edge to `height`.
f64 ozoneIntegral(const AtmosphereParameters &atmosphere, f64 height) {
    const f64 width = atmosphere.ozone_half_width;
    const f64 below = height - (atmosphere.ozone_center - width);
    const f64 above = (atmosphere.ozone_center + width) - height;
    if (below <= 0.0) {
        return 0.0;
    }
    if (above <= 0.0) {
        return width;
    }
    return height <= atmosphere.ozone_center ? (below * below) / (2.0 * width)
                                             : width - ((above * above) / (2.0 * width));
}

/// Optical depth straight up from `height` to the top, in closed form.
Eigen::Vector3d zenithOpticalDepth(const AtmosphereParameters &atmosphere, f64 height) {
    const f64 top = atmosphere.top_radius - atmosphere.bottom_radius;
    const auto exponential = [&](f64 scale_height) {
        return scale_height * (std::exp(-height / scale_height) - std::exp(-top / scale_height));
    };
    return (atmosphere.rayleigh_scattering * exponential(atmosphere.rayleigh_scale_height)) +
           (atmosphere.mie_extinction * exponential(atmosphere.mie_scale_height)) +
           (atmosphere.ozone_absorption * (ozoneIntegral(atmosphere, top) - ozoneIntegral(atmosphere, height)));
}

/// Optical depth along a ray to the top by a fine midpoint rule, with heights from the plain law of cosines.
Eigen::Vector3d marchedOpticalDepth(const AtmosphereParameters &atmosphere, f64 height, f64 mu) {
    const f64 radius = atmosphere.bottom_radius + height;
    const f64 length = (-radius * mu) + std::sqrt((radius * radius * ((mu * mu) - 1.0)) +
                                                  (atmosphere.top_radius * atmosphere.top_radius));
    constexpr u32 steps = 200000;
    const f64 step = length / steps;
    Eigen::Vector3d depth = Eigen::Vector3d::Zero();
    for (u32 index = 0; index < steps; ++index) {
        const f64 distance = (index + 0.5) * step;
        const f64 sample_radius = std::sqrt((radius * radius) + (distance * distance) + (2.0 * radius * distance * mu));
        depth += atmosphere.extinction(sample_radius - atmosphere.bottom_radius) * step;
    }
    return depth;
}

void expectRelativelyNear(const Eigen::Vector3d &actual, const Eigen::Vector3d &expected, f64 tolerance) {
    for (Eigen::Index channel = 0; channel < 3; ++channel) {
        EXPECT_NEAR(actual[channel], expected[channel], tolerance * expected[channel]) << "channel " << channel;
    }
}

TEST(AtmosphereTest, ZenithTransmittanceMatchesTheClosedFormOpticalDepth) {
    const AtmosphereParameters atmosphere;
    for (const f64 height : {0.0, 0.5, 12.0, 25.0, 37.0, 60.0}) {
        SCOPED_TRACE("height " + std::to_string(height));
        const Eigen::Vector3d expected = (-zenithOpticalDepth(atmosphere, height)).array().exp();
        expectRelativelyNear(atmosphere.transmittanceToTop(height, 1.0), expected, 1e-6);
    }
}

TEST(AtmosphereTest, SlantedTransmittanceMatchesAFineMarch) {
    const AtmosphereParameters atmosphere;
    for (const auto [height, mu] : {std::pair{0.0, 0.0}, std::pair{0.0, 0.05}, std::pair{1.0, 0.3},
                                    std::pair{10.0, -0.05}, std::pair{40.0, -0.1}, std::pair{80.0, 0.7}}) {
        SCOPED_TRACE("height " + std::to_string(height) + " mu " + std::to_string(mu));
        const Eigen::Vector3d expected = (-marchedOpticalDepth(atmosphere, height, mu)).array().exp();
        expectRelativelyNear(atmosphere.transmittanceToTop(height, mu), expected, 1e-4);
    }
}

TEST(AtmosphereTest, RaysThatHitTheGroundTransmitNothing) {
    const AtmosphereParameters atmosphere;
    constexpr f64 height = 10.0;
    const f64 radius = atmosphere.bottom_radius + height;
    const f64 horizon = -std::sqrt(1.0 - std::pow(atmosphere.bottom_radius / radius, 2.0));
    EXPECT_EQ(atmosphere.transmittanceToTop(height, -1.0), Eigen::Vector3d::Zero());
    EXPECT_EQ(atmosphere.transmittanceToTop(height, horizon - 1e-6), Eigen::Vector3d::Zero());
    EXPECT_GT(atmosphere.transmittanceToTop(height, horizon + 1e-6).minCoeff(), 0.0);
}

TEST(AtmosphereTest, ValidateRejectsUnphysicalParameters) {
    ASSERT_TRUE(AtmosphereParameters().validate());
    const std::vector<std::function<void(AtmosphereParameters &)>> breaks{
        [](AtmosphereParameters &value) { value.bottom_radius = 0.0; },
        [](AtmosphereParameters &value) { value.top_radius = value.bottom_radius; },
        [](AtmosphereParameters &value) { value.rayleigh_scale_height = 0.0; },
        [](AtmosphereParameters &value) { value.mie_scale_height = -1.0; },
        [](AtmosphereParameters &value) { value.ozone_half_width = 0.0; },
        [](AtmosphereParameters &value) { value.rayleigh_scattering.y() = -1e-3; },
        [](AtmosphereParameters &value) { value.ozone_absorption.z() = -1e-3; },
        [](AtmosphereParameters &value) { value.mie_extinction = value.mie_scattering * 0.5; },
        [](AtmosphereParameters &value) { value.mie_phase_g = 1.0; },
        [](AtmosphereParameters &value) { value.ground_albedo.x() = 1.5; },
        [](AtmosphereParameters &value) { value.top_radius = std::nan(""); },
    };
    for (usize index = 0; index < breaks.size(); ++index) {
        AtmosphereParameters atmosphere;
        breaks[index](atmosphere);
        EXPECT_FALSE(atmosphere.validate()) << index;
    }
}

} // namespace
} // namespace vernon::render
