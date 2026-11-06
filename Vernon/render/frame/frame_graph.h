#ifndef VERNON_RENDER_FRAME_GRAPH_H
#define VERNON_RENDER_FRAME_GRAPH_H

#include "render/frame/cascaded_shadows.h"
#include "render/frame/frame_feature.h"
#include "render/frame/frame_inputs.h"
#include "render/frame/post_passes.h"
#include "render/frame/render_graph.h"
#include "render/frame/scene_passes.h"
#include "render/material/material_instance_table.h"
#include "render/scene/geometry_table.h"
#include "render/scene/render_scene.h"
#include "render/texture/texture.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// Everything the frame topology depends on. The extent is not part of it: `FrameGraph::resize` rebinds attachments
/// without relinking.
struct FrameSettings {
    std::array<u32, 2> extent{};
    ShadowSettings shadows;
    SkyKind sky{SkyKind::None};
    /// None runs the high tier where the device has its capabilities and the compatibility tier elsewhere. A tier the
    /// device lacks the capabilities of fails the compile.
    Option<FrameTier> tier;
    /// Temporal antialiasing jitters every frame, so frames that must match exact images leave it off.
    Antialiasing antialiasing{Antialiasing::None};
    /// Features whose passes join the built-in ones, in stage order and then in this order
    /// (specs/render/frame_graph.md section 14).
    std::vector<std::shared_ptr<FrameFeature>> extensions;
};

struct FrameTelemetry {
    RenderGraphTelemetry graph;
    SceneTelemetry scene;
};

/// The frame of `specs/render/frame_graph.md`: the built-in scene, sky and post features of its tier and the settings'
/// extensions, declared on one render graph.
class FrameGraph {
public:
    static constexpr usize frames_in_flight = RenderGraph::frames_in_flight;

    /// The tables must outlive the frame graph. It consumes `scene`'s deltas, so it must be their only consumer.
    static Result<std::unique_ptr<FrameGraph>, std::string> compile(const FrameSettings &settings, RenderScene &scene,
                                                                    const GeometryTable &geometry,
                                                                    const MaterialInstanceTable &materials);

    FrameGraph(const FrameGraph &) = delete;
    FrameGraph &operator=(const FrameGraph &) = delete;
    ~FrameGraph();

    Result<Unit, std::string> resize(std::array<u32, 2> extent);
    /// Records, invokes and commits the frame into `display`, an RGBA8 color attachment of any extent, and returns
    /// once it is submitted. At most `frames_in_flight` frames are pending: frame f waits for frame
    /// f - frames_in_flight before it is submitted and reports that frame's device failure. The caller may release or
    /// rewrite what it passed as soon as this returns.
    Result<Unit, std::string> render(const FrameView &view, const FrameLighting &lighting, const FramePost &post,
                                     const Texture2D &display);
    /// Waits for every pending frame and reports the first that failed on the device.
    Result<Unit, std::string> finish();
    /// Checks the render graph and every feature, including the scene mirrors against the tables as last synchronized
    /// and the draw coverage of the last frame.
    Result<Unit, std::string> validate() const;

    /// The lit scene before post-processing, in the scene's units.
    const Texture2D &hdrColor() const;
    /// R32UInt, written by the forward pass: a selectable proxy's slot index + 1, and 0 where no selectable proxy is
    /// the nearest opaque or masked surface; translucent and additive draws leave it. Read it once the frame that
    /// wrote it has finished.
    const Texture2D &objectIds() const;
    /// `FrameTargets::object_motion`, written by the forward pass; read it once the frame that wrote it has finished.
    const Texture2D &objectMotion() const;
    const Texture2D &sceneDepth() const;
    /// D32Float atlas of `ShadowAtlas::layout(settings.shadows)`, written by the shadow pass.
    const Texture2D &shadowMap() const;
    FrameTier tier() const;
    FrameTelemetry telemetry() const;

private:
    struct State;
    explicit FrameGraph(std::unique_ptr<State> state);

    std::unique_ptr<State> state_;
};

} // namespace vernon::render

#endif
