#ifndef VERNON_RENDER_FRAME_ATMOSPHERE_H
#define VERNON_RENDER_FRAME_ATMOSPHERE_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>

#include <array>
#include <string>

namespace vernon::render {

/// A planet's atmosphere in Hillaire's parameterization (specs/render/design.md, "Atmosphere"), Earth's by default.
/// Lengths are kilometers and coefficients are per kilometer at the surface.
struct AtmosphereParameters {
    f64 bottom_radius{6360.0};
    f64 top_radius{6460.0};
    Eigen::Vector3d rayleigh_scattering{5.802e-3, 13.558e-3, 33.1e-3};
    f64 rayleigh_scale_height{8.0};
    Eigen::Vector3d mie_scattering{Eigen::Vector3d::Constant(3.996e-3)};
    Eigen::Vector3d mie_extinction{Eigen::Vector3d::Constant(4.44e-3)};
    f64 mie_scale_height{1.2};
    /// Cornette-Shanks asymmetry of the Mie phase function.
    f64 mie_phase_g{0.8};
    Eigen::Vector3d ozone_absorption{0.650e-3, 1.881e-3, 0.085e-3};
    /// Ozone density is max(0, 1 - |height - center| / half_width).
    f64 ozone_center{25.0};
    f64 ozone_half_width{15.0};
    /// Lambertian albedo of the planet's surface.
    Eigen::Vector3d ground_albedo{Eigen::Vector3d::Constant(0.3)};

    Result<Unit, std::string> validate() const;
    /// Extinction per kilometer at `height` kilometers above the surface.
    Eigen::Vector3d extinction(f64 height) const;
    /// Transmittance from `height` kilometers above the surface, inside the atmosphere, along a ray at cosine zenith
    /// angle `mu` to the top of the atmosphere; zero when the planet blocks the ray.
    Eigen::Vector3d transmittanceToTop(f64 height, f64 mu) const;
};

/// The extents the sky Programs in frontend/python/engine/render/shader/atmosphere.py are cooked for: their draws and
/// launch grids cover exactly these texels.
constexpr std::array<u32, 2> transmittance_lut_extent{256, 64};
constexpr std::array<u32, 2> multi_scattering_lut_extent{32, 32};
constexpr std::array<u32, 2> sky_view_lut_extent{192, 108};
/// The high tier's aerial perspective volume.
constexpr std::array<u32, 3> aerial_perspective_extent{32, 32, 32};
/// The compatibility tier's: the volume's slices as 32 by 32 tiles, 8 to a row.
constexpr std::array<u32, 2> aerial_perspective_atlas_extent{256, 128};

} // namespace vernon::render

#endif
