#ifndef VERNON_RENDER_FRAME_INPUTS_H
#define VERNON_RENDER_FRAME_INPUTS_H

#include "render/frame/atmosphere.h"
#include "render/frame/cascaded_shadows.h"
#include "render/texture/texture.h"
#include "utils/types.h"

#include <Eigen/Core>

namespace vernon::render {

/// What the frame shows where no opaque or masked surface is drawn. `Atmosphere` also attenuates the light reaching
/// surfaces and hazes them with distance; `None` leaves the clear color.
enum class SkyKind : u8 { None, CubeMap, Atmosphere };

/// Exponential height fog over a CubeMap sky's opaque surfaces, in the sky's horizon color (design.md, "Height fog").
struct FrameFog {
    /// Extinction per meter at `height`; 0 draws no fog.
    f32 density{0.0F};
    /// Per meter: the density divides by e every 1 / falloff meters up; positive.
    f32 falloff{0.02F};
    /// World meters along `up`.
    f32 height{0.0F};
    /// Unit world up.
    Eigen::Vector3f up{Eigen::Vector3f::UnitY()};
};

/// The per-frame inputs of the settings' sky; each kind reads only its own.
struct FrameSky {
    /// Radiance in the scene's units; required while the sky is CubeMap.
    TextureCubeMap cube_map;
    FrameFog fog;
    AtmosphereParameters atmosphere;
    /// The planet's center in world meters, so the default puts the origin on the surface.
    Eigen::Vector3d planet_center{0.0, -6360.0e3, 0.0};
    /// Angular radius of the sun disk in radians, the Sun's as seen from Earth by default.
    f64 sun_angular_radius{0.004756};
};

struct FrameLighting {
    /// Unit direction from surfaces toward the light.
    Eigen::Vector3f direction{Eigen::Vector3f::UnitY()};
    /// Under an Atmosphere sky, the sun's illuminance outside the atmosphere, attenuated for surfaces by the
    /// transmittance toward the sun at the camera's height (design.md, "Atmosphere").
    Eigen::Vector3f radiance{Eigen::Vector3f::Zero()};
    Eigen::Vector3f ambient{Eigen::Vector3f::Zero()};
    /// Scales the light the sky's cube map casts on surfaces, diffuse and reflected (design.md, "Sky light"); 0 leaves
    /// `ambient` the only indirect light. A frame without a cube map in `sky` casts none.
    f32 sky_light{0.0F};
    FrameShadows shadows;
    FrameSky sky;
};

enum class ExposureMode : u8 { Auto, Fixed };

/// Exposure in EV100, the exposure value at ISO 100 (design.md, "Post-processing"): a scene metered at EV100 e
/// maps luminance 1.2 * 2^e to the sensor's saturation, and a higher EV100 darkens the image.
struct FrameExposure {
    ExposureMode mode{ExposureMode::Auto};
    /// Stops added after metering or fixing the exposure; positive brightens.
    f32 compensation{0.0F};
    /// The EV100 the Fixed mode exposes for.
    f32 fixed_ev100{0.0F};
    /// The Auto mode meters into [min_ev100, max_ev100].
    f32 min_ev100{-10.0F};
    f32 max_ev100{20.0F};
    /// The Auto mode meters the texels ranked between these fractions of the frame by luminance, so dark corners and
    /// highlights do not drive it.
    f32 low_fraction{0.1F};
    f32 high_fraction{0.9F};
    /// Adaptation rates in 1/s toward a brighter and toward a darker metered EV100; the first frame takes it at once.
    f32 speed_up{3.0F};
    f32 speed_down{1.0F};
};

struct FramePost {
    FrameExposure exposure;
    /// The bloom's share of the displayed color, in [0, 1].
    f32 bloom_intensity{0.04F};
    /// The grading look in AgX's display space (design.md, "Post-processing"): the tone curve's output is raised to
    /// `contrast`, positive, then its chroma scaled by `saturation`, non-negative; 1 keeps the base look.
    f32 contrast{1.0F};
    f32 saturation{1.0F};
    /// Seconds since the previous frame, which the Auto exposure adapts over; 0 holds the adapted exposure.
    f32 delta_seconds{0.0F};
    /// In [0, 1]: how much the display sharpens a temporally antialiased scene, which the resolve softens (design.md,
    /// "Temporal antialiasing"). Without temporal antialiasing it sharpens nothing, since it would sharpen the
    /// aliasing.
    f32 sharpness{0.5F};
};

} // namespace vernon::render

#endif
