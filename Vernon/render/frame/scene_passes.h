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
    u64 object_set_builds{};
    /// Geometry sets built for drawn proxies' instance data, one per new instance a drawn proxy shows (a skinned
    /// proxy's bones upload).
    u64 instance_uploads{};
    /// Visible proxies outside the view frustum, counted in every frame they are: their depth and opaque color draws
    /// draw no instances and they are not drawn translucent, but they still draw into the shadow pass when they cast
    /// shadows.
    u64 view_culled_proxies{};
};

/// The scene's cascaded shadow, depth prepass, forward opaque/masked and back-to-front translucent/additive passes.
/// Device buffers, pipelines and binding sets are mirrors of the tables, rebuilt only when a row's revision or a
/// proxy's transform or pose changes; a Dynamic geometry's writes upload what changed into its buffers in place.
class ScenePasses final : public FrameFeature {
public:
    /// The tables must outlive the feature. It consumes `scene`'s deltas, so it must be their only consumer.
    ScenePasses(RenderScene &scene, const GeometryTable &geometry, const MaterialInstanceTable &materials,
                const ShadowSettings &shadows);
    ~ScenePasses() override;

    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override;
    Result<Unit, std::string> linked(RenderGraph &graph) override;
    Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) override;
    /// Checks the mirrors against the tables as last synchronized and the draw coverage of the last frame.
    Result<Unit, std::string> validate(const RenderGraph &graph) const override;

    /// D32Float atlas of `ShadowAtlas::layout(shadows)`, written by the shadow pass.
    GraphTexture shadowMap() const;
    const SceneTelemetry &telemetry() const;

private:
    struct State;
    std::unique_ptr<State> state_;
};

} // namespace vernon::render

#endif
