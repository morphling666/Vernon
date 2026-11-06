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

/// Which implementation of each built-in feature a frame runs (specs/architecture.md section 8.3).
enum class FrameTier : u8 {
    /// Compute and storage buffers: OpenGL 4.3, OpenGL ES 3.1 and the explicit APIs.
    High,
    /// GLSL 330 and GLSL ES 300 Programs only: OpenGL 3.3 and OpenGL ES 3.0.
    Compatibility,
};

inline const char *frameTierName(FrameTier tier) { return tier == FrameTier::High ? "high" : "compatibility"; }

/// Device capabilities a feature's Programs may need.
struct FrameCapabilities {
    bool compute{};
    bool storage_buffers{};

    /// What every device that runs `tier` has.
    static FrameCapabilities of(FrameTier tier) {
        return tier == FrameTier::High ? FrameCapabilities{true, true} : FrameCapabilities{};
    }

    /// The capabilities of `needed` this lacks, comma separated; empty when it has them all.
    std::string missing(const FrameCapabilities &needed) const {
        std::string names;
        const auto lacks = [&](bool needs, bool has, const char *name) {
            if (needs && !has) {
                names += names.empty() ? name : std::string(", ") + name;
            }
        };
        lacks(needed.compute, compute, "compute");
        lacks(needed.storage_buffers, storage_buffers, "storage buffers");
        return names;
    }
};

/// The textures every feature of a frame may declare accesses to (specs/render/frame_graph.md section 14).
struct FrameTargets {
    /// RGBA16Float, the lit scene before post-processing.
    GraphTexture hdr_color;
    /// D32Float.
    GraphTexture scene_depth;
    /// R32UInt, of the nearest opaque or masked surface: its proxy's slot index + 1 if the proxy is Selectable, else
    /// 0, plus `selected_object_bit` if it is Selected. 0 where no surface is.
    GraphTexture object_ids;
    /// RG16Float, of the nearest opaque or masked surface: its motion since the previous frame in texture coordinates,
    /// less the motion its depth reprojected by the camera's motion gives. 0 where nothing moved or no surface is.
    GraphTexture object_motion;
    /// Imported RGBA8UNorm, of any extent.
    GraphTexture display;
};

struct FrameInputs {
    const FrameView &view;
    /// The camera of the frame rendered before; `view`'s own, unjittered, for the first frame.
    const PreviousFrameView &previous;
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

    /// The capabilities the feature's Programs need; a frame whose tier lacks one rejects the feature.
    virtual FrameCapabilities requirements() const { return {}; }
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
