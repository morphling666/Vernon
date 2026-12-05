#include "render/frame/atmosphere.h"

#include <algorithm>
#include <cmath>

namespace vernon::render {
namespace {

/// r^2 - R^2 at `height`, formed as h (2R + h) so that meters survive next to planet radii.
f64 radialExcess(f64 bottom_radius, f64 height) { return height * ((2.0 * bottom_radius) + height); }

f64 heightAlong(const AtmosphereParameters &atmosphere, f64 height, f64 mu, f64 distance) {
    const f64 radius = atmosphere.bottom_radius + height;
    const f64 excess = radialExcess(atmosphere.bottom_radius, height) + (distance * (distance + (2.0 * radius * mu)));
    return excess / (std::sqrt(std::max(excess + (atmosphere.bottom_radius * atmosphere.bottom_radius), 0.0)) +
                     atmosphere.bottom_radius);
}

} // namespace

Result<Unit, std::string> AtmosphereParameters::validate() const {
    const auto non_negative = [](const Eigen::Vector3d &value) { return (value.array() >= 0.0).all(); };
    if (!(bottom_radius > 0.0) || !(top_radius > bottom_radius)) {
        return Err("atmosphere radii must satisfy 0 < bottom_radius < top_radius");
    }
    if (!(rayleigh_scale_height > 0.0) || !(mie_scale_height > 0.0) || !(ozone_half_width > 0.0)) {
        return Err("atmosphere scale heights and the ozone half width must be positive");
    }
    if (!non_negative(rayleigh_scattering) || !non_negative(mie_scattering) || !non_negative(ozone_absorption) ||
        !(mie_extinction.array() >= mie_scattering.array()).all()) {
        return Err("atmosphere coefficients must be non-negative, with Mie extinction at least Mie scattering");
    }
    if (!(std::abs(mie_phase_g) < 1.0)) {
        return Err("atmosphere Mie asymmetry must lie in (-1, 1)");
    }
    if (!non_negative(ground_albedo) || !(ground_albedo.array() <= 1.0).all()) {
        return Err("atmosphere ground albedo must lie in [0, 1]");
    }
    return Ok(unit);
}

Eigen::Vector3d AtmosphereParameters::extinction(f64 height) const {
    const f64 ozone = std::max(1.0 - (std::abs(height - ozone_center) / ozone_half_width), 0.0);
    return (rayleigh_scattering * std::exp(-height / rayleigh_scale_height)) +
           (mie_extinction * std::exp(-height / mie_scale_height)) + (ozone_absorption * ozone);
}

Eigen::Vector3d AtmosphereParameters::transmittanceToTop(f64 height, f64 mu) const {
    const f64 radius = bottom_radius + height;
    if (mu < 0.0 && (radius * radius * mu * mu) >= radialExcess(bottom_radius, height)) {
        return Eigen::Vector3d::Zero();
    }
    const f64 length = std::max(
        (-radius * mu) + std::sqrt(std::max((radius * radius * ((mu * mu) - 1.0)) + (top_radius * top_radius), 0.0)),
        0.0);
    // Composite Simpson: the integrand is smooth but for the ozone tent's two kinks, whose error the interval count
    // bounds far below what the sun's color can show.
    constexpr u32 intervals = 512;
    const f64 step = length / intervals;
    Eigen::Vector3d optical_depth = Eigen::Vector3d::Zero();
    for (u32 index = 0; index <= intervals; ++index) {
        const f64 weight = index == 0 || index == intervals ? 1.0 : (index % 2 == 1 ? 4.0 : 2.0);
        optical_depth += weight * extinction(heightAlong(*this, height, mu, index * step));
    }
    return (-optical_depth * (step / 3.0)).array().exp();
}

} // namespace vernon::render
