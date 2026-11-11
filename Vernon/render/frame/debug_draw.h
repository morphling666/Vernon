#ifndef VERNON_RENDER_FRAME_DEBUG_DRAW_H
#define VERNON_RENDER_FRAME_DEBUG_DRAW_H

#include "render/frame/frame_feature.h"
#include "render/scene/render_scene.h"

#include <Eigen/Geometry>

#include <array>
#include <memory>
#include <vector>

namespace vernon::backend {
class DeviceBuffer;
} // namespace vernon::backend

namespace vernon::render {

enum class DebugDepth : u8 {
    /// Hidden where the scene is nearer.
    Tested,
    /// Drawn over the scene.
    AlwaysVisible,
};

/// Display-encoded RGBA; alpha composites the line over the display image.
using DebugColor = std::array<f32, 4>;

/// Immediate-mode lines over the display image, in the Overlay stage (frame_graph.md section 16): what is drawn
/// between two frames is shown by the second only. Not built in: applications add it through
/// `FrameSettings::extensions`.
class DebugDraw final : public FrameFeature {
public:
    DebugDraw();
    ~DebugDraw() override;

    void line(const Eigen::Vector3d &from, const Eigen::Vector3d &to, const DebugColor &color,
              DebugDepth depth = DebugDepth::Tested);
    /// The twelve edges of `bounds` under `transform`, as a proxy's local bounds are placed.
    void box(const geometry::AxisAlignedBound3f &bounds, const ProxyTransform &transform, const DebugColor &color,
             DebugDepth depth = DebugDepth::Tested);
    /// Three great circles about the axes, `segments` lines each.
    void sphere(const Eigen::Vector3d &center, f64 radius, const DebugColor &color,
                DebugDepth depth = DebugDepth::Tested, u32 segments = 32);
    /// The lines the next frame will draw.
    usize pendingLines() const { return lines_.size(); }

    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override;
    Result<Unit, std::string> linked(RenderGraph &graph) override;
    /// Rejects non-finite positions, colors outside [0, 1] and more lines than one draw takes. The pending lines are
    /// consumed either way.
    Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) override;

private:
    struct Line {
        Eigen::Vector3d from;
        Eigen::Vector3d to;
        DebugColor color;
        DebugDepth depth;
    };

    Result<program::ProgramGraphicsRecording, std::string> record(const std::vector<Line> &lines,
                                                                  const Eigen::Vector3d &camera) const;

    std::vector<Line> lines_;
    GraphPass pass_;
    std::shared_ptr<program::ProgramExecutable> program_;
    std::shared_ptr<const program::ProgramGraphicsPipeline> pipeline_;
    std::shared_ptr<backend::DeviceBuffer> placeholder_;
};

} // namespace vernon::render

#endif
