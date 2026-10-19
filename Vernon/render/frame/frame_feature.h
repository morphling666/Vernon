#ifndef VERNON_RENDER_FRAME_FEATURE_H
#define VERNON_RENDER_FRAME_FEATURE_H

#include "render/frame/frame_inputs.h"
#include "render/frame/frame_view.h"
#include "render/frame/render_graph.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>

#include <string>

namespace vernon::render {

/// Set in an `object_ids` texel whose proxy is Selected; the remaining bits are the ID.
inline constexpr u32 selected_object_bit = 1U << 31U;

/// The textures every feature of a frame may declare accesses to (specs/render/frame_graph.md section 14).
struct FrameTargets {
    /// RGBA16Float, the lit scene before post-processing.
    GraphTexture hdr_color;
    /// D32Float.
    GraphTexture scene_depth;
    /// R32UInt, of the nearest opaque or masked surface: its proxy's slot index + 1 if the proxy is Selectable, else
    /// 0, plus `selected_object_bit` if it is Selected. 0 where no surface is.
    GraphTexture object_ids;
    /// Imported RGBA8UNorm, of any extent.
    GraphTexture display;
};

struct FrameInputs {
    const FrameView &view;
    const FrameLighting &lighting;
    const FramePost &post;
    /// `lighting.radiance` as it reaches surfaces: attenuated by the atmosphere under an Atmosphere sky.
    Eigen::Vector3f surface_radiance;
};

class FrameGraph;

/// Declares passes and textures on a frame's render graph and feeds them every frame. An instance serves one frame
/// graph at a time, because the handles it keeps name that frame's passes and textures.
class FrameFeature {
public:
    FrameFeature() = default;
    FrameFeature(const FrameFeature &) = delete;
    FrameFeature &operator=(const FrameFeature &) = delete;
    virtual ~FrameFeature() = default;

    /// Declares the feature's textures and passes.
    virtual Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) = 0;
    /// Runs once the graph is compiled, before the first frame: what needs linked passes, such as pipelines.
    virtual Result<Unit, std::string> linked(RenderGraph & /*graph*/) { return Ok(unit); }
    /// Runs before every frame: sets the passes' values, records their draws and supplies their imports.
    virtual Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) = 0;
    /// Checks the feature's own invariants against the graph as last prepared.
    virtual Result<Unit, std::string> validate(const RenderGraph & /*graph*/) const { return Ok(unit); }

private:
    friend class FrameGraph;
    bool attached_{false};
};

} // namespace vernon::render

#endif
