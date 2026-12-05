#ifndef VERNON_RENDER_FRAME_SCENE_PASSES_H
#define VERNON_RENDER_FRAME_SCENE_PASSES_H

#include "render/frame/cascaded_shadows.h"
#include "render/frame/frame_feature.h"
#include "render/material/material_instance_table.h"
#include "render/scene/geometry_table.h"
#include "render/scene/render_scene.h"

#include <memory>

namespace vernon::render {

/// Counters accumulated since the feature was set up.
struct SceneTelemetry {
    u64 pipeline_builds{};
    u64 geometry_uploads{};
    /// In-place rewrites of a Dynamic geometry's existing buffers, one per frame that sees new `GeometryTable::write`s.
    u64 geometry_writes{};
    /// The bytes those rewrites uploaded: what changed since the buffers' contents, not the whole buffers.
    u64 geometry_write_bytes{};
    u64 material_set_builds{};
    /// Instance rows written for proxies added, moved or given other flags.
    u64 instance_writes{};
    /// Rebuilds of who draws together, one per frame whose scene or tables changed it.
    u64 batch_builds{};
    /// Sets sealed for a range of a pass's instance row lists.
    u64 instance_set_builds{};
    /// Geometry sets built for drawn proxies' kind data, one per new kind data a drawn proxy shows (a skinned
    /// proxy's bones upload).
    u64 kind_data_uploads{};
    /// Visible proxies outside the view frustum, counted in every frame they are: their depth and opaque color batches
    /// draw none of their instances and they are not drawn translucent, but they still draw into the shadow pass when
    /// they cast shadows.
    u64 view_culled_proxies{};
    /// Instances outside the view frustum of proxies with instances whose bounds reach into it, counted the same way.
    u64 view_culled_instances{};
};

/// The scene's cascaded shadow, depth prepass, forward opaque/masked and back-to-front translucent/additive passes.
/// Device buffers, pipelines and binding sets are mirrors of the tables, rebuilt only when a row's revision or a
/// proxy's pose changes; a Dynamic geometry's writes upload what changed into its buffers in place. Each proxy is an
/// instance row, and the sections that share their sets and index range draw as one instanced draw per pass.
class ScenePasses final : public FrameFeature {
public:
    /// The tables must outlive the feature. It consumes `scene`'s deltas, so it must be their only consumer. With
    /// `sky_light` the frames' CubeMap sky lights surfaces (design.md, "Sky light"); without it they cast no sky light
    /// and project none. The high tier culls instances on the device in the frame, the compatibility tier on the host
    /// before it.
    ScenePasses(RenderScene &scene, const GeometryTable &geometry, const MaterialInstanceTable &materials,
                const ShadowSettings &shadows, bool sky_light, FrameTier tier);
    ~ScenePasses() override;

    FrameCapabilities requirements() const override;
    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override;
    Result<Unit, std::string> linked(RenderGraph &graph) override;
    Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) override;
    /// Checks the mirrors against the tables as last synchronized and the draw coverage of the last frame.
    Result<Unit, std::string> validate(const RenderGraph &graph) const override;

    /// D32Float atlas of `ShadowAtlas::layout(shadows)`, written by the shadow pass.
    GraphTexture shadowMap() const;
    const SceneTelemetry &telemetry() const;
    /// Once the graph finished its frames: on the high tier, reads back what the newest frame's cull drew, which
    /// `view_culled_instances` and `countDraws` then count. Frames it does not follow count no culled instances.
    Result<Unit, std::string> settle();
    /// Adds the draws `settle` read back to the opaque passes of `graph`, the telemetry of the frame it settled; the
    /// recordings of those passes draw device streams, whose draws the host does not see.
    void countDraws(RenderGraphTelemetry &graph) const;

private:
    struct State;
    std::unique_ptr<State> state_;
};

} // namespace vernon::render

#endif
