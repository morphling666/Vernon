#include "render/frame/sky_passes.h"

#include "render/frame/frame_values.h"

#include <algorithm>
#include <cmath>

namespace vernon::render {
namespace {

constexpr f64 meters_per_kilometer = 1000.0;

/// The camera in the atmosphere's frame: kilometers from the planet's center.
struct PlanetCamera {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    /// Above the surface, formed in f64: the GPU could not subtract the radii without losing meters.
    f64 height{};
    Eigen::Vector3d up{Eigen::Vector3d::UnitY()};
};

PlanetCamera planetCamera(const FrameView &view, const FrameSky &sky) {
    PlanetCamera camera;
    camera.position = (view.position - sky.planet_center) / meters_per_kilometer;
    const f64 distance = camera.position.norm();
    camera.height = distance - sky.atmosphere.bottom_radius;
    if (distance > 0.0) {
        camera.up = camera.position / distance;
    }
    return camera;
}

Eigen::Vector3d sunDirection(const FrameLighting &lighting) { return lighting.direction.cast<f64>().normalized(); }

StructFields mediumFields(const AtmosphereParameters &atmosphere) {
    return {{"rayleigh_scattering", xyz0(atmosphere.rayleigh_scattering)},
            {"mie_scattering", xyz0(atmosphere.mie_scattering)},
            {"mie_extinction", xyz0(atmosphere.mie_extinction)},
            {"ozone_absorption", xyz0(atmosphere.ozone_absorption)},
            {"ground_albedo", xyz0(atmosphere.ground_albedo)},
            {"bottom_radius", {atmosphere.bottom_radius}},
            {"top_radius", {atmosphere.top_radius}},
            {"rayleigh_density_scale", {-1.0 / atmosphere.rayleigh_scale_height}},
            {"mie_density_scale", {-1.0 / atmosphere.mie_scale_height}},
            {"mie_phase_g", {atmosphere.mie_phase_g}},
            {"ozone_center", {atmosphere.ozone_center}},
            {"ozone_half_width", {atmosphere.ozone_half_width}}};
}

StructFields atmosphereViewFields(const PlanetCamera &camera, const FrameLighting &lighting) {
    return {{"camera", xyz0(camera.position)},
            {"sun_direction", xyz0(sunDirection(lighting))},
            {"sun_illuminance", xyz0(lighting.radiance)},
            {"camera_height", {camera.height}},
            {"sun_cos_radius", {std::cos(lighting.sky.sun_angular_radius)}}};
}

/// Maps (NDC x, NDC y, stored depth, 1) to camera-relative world meters. Stored depth d is NDC z = 2d - 1 because the
/// frame's projections use OpenGL's depth range.
Eigen::Matrix4f screenToWorld(const FrameView &view) {
    Eigen::Matrix4d depth_to_ndc = Eigen::Matrix4d::Identity();
    depth_to_ndc(2, 2) = 2.0;
    depth_to_ndc(2, 3) = -1.0;
    return ((view.projection.cast<f64>() * view.view.cast<f64>()).inverse() * depth_to_ndc).cast<f32>();
}

StructFields rayFields(const FrameView &view) { return {{"screen_to_world", rowMajor(screenToWorld(view))}}; }

// The fog's color is read from the mip about this many texels wide, so it is the sky around a direction, not its
// clouds.
constexpr f64 fog_color_texels = 8.0;

Result<StructFields, std::string> fogFields(const FrameView &view, const FrameSky &sky) {
    const FrameFog &fog = sky.fog;
    if (!(fog.density >= 0.0F && fog.falloff > 0.0F && std::isfinite(fog.density) && std::isfinite(fog.falloff) &&
          std::isfinite(fog.height) && fog.up.allFinite() && fog.up.norm() > 0.0F)) {
        return Err("fog needs a non-negative density, a positive falloff, a finite height and a non-zero up");
    }
    const Eigen::Vector3d up = fog.up.cast<f64>().normalized();
    const f64 above = view.position.dot(up) - static_cast<f64>(fog.height);
    const f64 camera_density = static_cast<f64>(fog.density) * std::exp(-static_cast<f64>(fog.falloff) * above);
    const TextureCubeMapDescriptor &descriptor = sky.cube_map.descriptor();
    const f64 lod = std::clamp(std::log2(static_cast<f64>(descriptor.size[0]) / fog_color_texels), 0.0,
                               static_cast<f64>(descriptor.mip_levels - 1));
    return Ok(StructFields{{"up", xyz0(up)},
                           {"camera_density", {std::min(camera_density, 1.0e6)}},
                           {"falloff", {fog.falloff}},
                           {"lod", {lod}}});
}

GraphTexture lut(RenderGraphBuilder &builder, const char *name, std::array<u32, 2> extent) {
    return builder.createTexture(
        {name, TextureDimension::Texture2D, TextureFormat::RGBA16Float, std::array<u32, 3>{extent[0], extent[1], 1}});
}

} // namespace

Result<Eigen::Vector3f, std::string> surfaceRadiance(SkyKind sky, const FrameView &view,
                                                     const FrameLighting &lighting) {
    if (sky != SkyKind::Atmosphere) {
        return Ok(Eigen::Vector3f(lighting.radiance));
    }
    auto valid = lighting.sky.atmosphere.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    // The sun's transmittance to surfaces, taken at the camera's height. A camera above the atmosphere sees the ground,
    // so it takes the ground below it, which shares its zenith.
    const PlanetCamera camera = planetCamera(view, lighting.sky);
    const AtmosphereParameters &atmosphere = lighting.sky.atmosphere;
    const f64 thickness = atmosphere.top_radius - atmosphere.bottom_radius;
    const f64 height = camera.height > thickness ? 0.0 : std::max(camera.height, 0.0);
    const Eigen::Vector3d transmittance = atmosphere.transmittanceToTop(height, camera.up.dot(sunDirection(lighting)));
    return Ok(Eigen::Vector3f(lighting.radiance.cwiseProduct(transmittance.cast<f32>())));
}

FrameCapabilities SkyPasses::requirements() const {
    // The high tier's aerial perspective volume is a compute pass.
    return {kind_ == SkyKind::Atmosphere && tier_ == FrameTier::High, false};
}

Result<Unit, std::string> SkyPasses::setup(RenderGraphBuilder &builder, const FrameTargets &targets) {
    const GraphColorAttachment composite{0, targets.hdr_color, program::ProgramAttachmentLoadOperation::Preserve};
    // The sky samples the depth the opaque passes tested against and composites over their color.
    if (kind_ == SkyKind::CubeMap) {
        environment_ = builder.importTexture("environment", TextureDimension::Cube, TextureFormat::RGBA16Float);
        sky_ = builder.addPass(fullscreenPass("sky", FrameStage::Sky, "pipelines/sky/cube_map"))
                   .value("rays")
                   .value("fog")
                   .texture("scene_depth", targets.scene_depth)
                   .texture("environment", environment_)
                   .color(composite)
                   .pass();
        return Ok(unit);
    }
    if (kind_ != SkyKind::Atmosphere) {
        return Err("a sky feature needs a CubeMap or Atmosphere sky");
    }
    const GraphTexture transmittance = lut(builder, "transmittance", transmittance_lut_extent);
    const GraphTexture multi_scattering = lut(builder, "multi_scattering", multi_scattering_lut_extent);
    const GraphTexture sky_view = lut(builder, "sky_view", sky_view_lut_extent);
    const bool high = tier_ == FrameTier::High;
    const GraphTexture aerial_perspective =
        high ? builder.createTexture({"aerial_perspective", TextureDimension::Texture3D, TextureFormat::RGBA16Float,
                                      aerial_perspective_extent})
             : lut(builder, "aerial_perspective", aerial_perspective_atlas_extent);
    const SamplerDescriptor3D linear = clampedLinearSampler();
    // Each LUT pass draws all of its LUT, so nothing it held before matters.
    const auto drawn = [](GraphTexture lut) {
        return GraphColorAttachment{0, lut, program::ProgramAttachmentLoadOperation::Discard};
    };
    transmittance_ =
        builder.addPass(fullscreenPass("transmittance", FrameStage::Precompute, "pipelines/sky/transmittance"))
            .value("medium")
            .color(drawn(transmittance))
            .pass();
    multi_scattering_ =
        builder.addPass(fullscreenPass("multi_scattering", FrameStage::Precompute, "pipelines/sky/multi_scattering"))
            .value("medium")
            .texture("transmittance", transmittance)
            .sampler("lut_sampler", linear)
            .color(drawn(multi_scattering))
            .pass();
    const auto viewScattering = [&](GraphPassDesc desc) {
        PassBuilder pass = builder.addPass(std::move(desc));
        pass.value("medium")
            .value("view")
            .texture("transmittance", transmittance)
            .texture("multi_scattering", multi_scattering)
            .sampler("lut_sampler", linear);
        return pass;
    };
    sky_view_ = viewScattering(fullscreenPass("sky_view", FrameStage::Precompute, "pipelines/sky/sky_view"))
                    .color(drawn(sky_view))
                    .pass();
    if (high) {
        aerial_perspective_ =
            viewScattering({"aerial_perspective", FrameStage::Precompute, "pipelines/high/sky/aerial_perspective"})
                .value("rays")
                .texture("volume", aerial_perspective)
                .pass();
    } else {
        aerial_perspective_ = viewScattering(fullscreenPass("aerial_perspective", FrameStage::Precompute,
                                                            "pipelines/compatibility/sky/aerial_perspective"))
                                  .value("rays")
                                  .color(drawn(aerial_perspective))
                                  .pass();
    }
    sky_ = viewScattering(
               fullscreenPass("sky", FrameStage::Sky,
                              high ? "pipelines/high/sky/atmosphere" : "pipelines/compatibility/sky/atmosphere"))
               .value("rays")
               .texture("scene_depth", targets.scene_depth)
               .texture("sky_view", sky_view)
               .texture("aerial_perspective", aerial_perspective)
               .color(composite)
               .pass();
    return Ok(unit);
}

Result<Unit, std::string> SkyPasses::prepare(RenderGraph &graph, const FrameInputs &inputs) {
    if (kind_ == SkyKind::CubeMap) {
        const FrameSky &sky = inputs.lighting.sky;
        if (!sky.cube_map.valid()) {
            return Err("a CubeMap sky needs a cube map in FrameSky");
        }
        auto rays = setStruct(graph, {sky_}, "rays", rayFields(inputs.view));
        if (!rays) {
            return rays;
        }
        auto fog = fogFields(inputs.view, sky);
        if (!fog) {
            return Err(std::move(fog).unwrap_err());
        }
        auto fogged = setStruct(graph, {sky_}, "fog", std::move(fog).unwrap());
        if (!fogged) {
            return fogged;
        }
        return graph.provide(environment_, sky.cube_map);
    }
    return prepareAtmosphere(graph, inputs);
}

Result<Unit, std::string> SkyPasses::prepareAtmosphere(RenderGraph &graph, const FrameInputs &inputs) {
    const FrameLighting &lighting = inputs.lighting;
    const FrameSky &sky = lighting.sky;
    auto valid = sky.atmosphere.validate();
    if (!valid) {
        return valid;
    }
    if (!(sky.sun_angular_radius > 0.0) || !(sky.sun_angular_radius < 0.5 * EIGEN_PI)) {
        return Err("sun angular radius must lie in (0, pi / 2)");
    }
    auto medium = setStruct(graph, {transmittance_, multi_scattering_, sky_view_, aerial_perspective_, sky_}, "medium",
                            mediumFields(sky.atmosphere));
    if (!medium) {
        return medium;
    }
    auto view = setStruct(graph, {sky_view_, aerial_perspective_, sky_}, "view",
                          atmosphereViewFields(planetCamera(inputs.view, sky), lighting));
    if (!view) {
        return view;
    }
    return setStruct(graph, {aerial_perspective_, sky_}, "rays", rayFields(inputs.view));
}

} // namespace vernon::render
