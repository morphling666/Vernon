#ifndef VERNON_RENDER_FRAME_SKY_PASSES_H
#define VERNON_RENDER_FRAME_SKY_PASSES_H

#include "render/frame/atmosphere.h"
#include "render/frame/frame_feature.h"
#include "render/frame/frame_values.h"

namespace vernon::render {

/// The `medium` Struct the atmosphere Programs read for `atmosphere`.
StructFields mediumFields(const AtmosphereParameters &atmosphere);

/// `lighting.radiance` as it reaches surfaces under a `sky` sky (FrameInputs::surface_radiance).
Result<Eigen::Vector3f, std::string> surfaceRadiance(SkyKind sky, const FrameView &view, const FrameLighting &lighting);

/// The sky drawn over what the opaque passes left uncovered and, for an Atmosphere sky, the LUT passes it and the
/// aerial perspective read (design.md, "Atmosphere").
class SkyPasses final : public FrameFeature {
public:
    /// `kind` is CubeMap or Atmosphere. The high tier's aerial perspective is a compute volume; the compatibility
    /// tier's draws its slices into an atlas.
    SkyPasses(SkyKind kind, FrameTier tier) : kind_(kind), tier_(tier) {}

    FrameCapabilities requirements() const override;
    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override;
    Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) override;

private:
    Result<Unit, std::string> prepareAtmosphere(RenderGraph &graph, const FrameInputs &inputs);

    SkyKind kind_;
    FrameTier tier_;
    GraphPass sky_;
    // Only an Atmosphere sky has the LUT passes.
    GraphPass transmittance_;
    GraphPass multi_scattering_;
    GraphPass sky_view_;
    GraphPass aerial_perspective_;
    // Imported; only a CubeMap sky has it.
    GraphTexture environment_;
};

} // namespace vernon::render

#endif
