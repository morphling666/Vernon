#ifndef VERNON_RENDER_FRAME_RENDER_GRAPH_H
#define VERNON_RENDER_FRAME_RENDER_GRAPH_H

#include "program/core/program_asset.h"
#include "program/core/program_binding.h"
#include "program/core/program_invocation.h"
#include "program/core/program_recording.h"
#include "render/texture/texture.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <array>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace vernon::render {

/// Where a pass runs: passes run in stage order and, within a stage, in the order they were added
/// (specs/render/frame_graph.md section 14).
enum class FrameStage : u8 { Precompute, Shadows, Depth, Opaque, Sky, Translucent, PostProcess, Display, Overlay };

struct GraphTexture {
    u32 index{std::numeric_limits<u32>::max()};
};

struct GraphPass {
    u32 index{std::numeric_limits<u32>::max()};
};

/// ceil(frame extent / divisor) on both axes, so a divided extent never reaches zero.
struct FrameRelative {
    u32 divisor{1};
};

enum class TextureLifetime : u8 {
    /// Undefined when the frame begins, so a pass must write it before any pass reads it.
    Frame,
    /// Zero when created and carried from frame to frame. A frame-relative one is created again at zero when the frame
    /// resizes, so what it carries starts over.
    Persistent,
};

struct GraphTextureDesc {
    std::string name;
    TextureDimension dimension{TextureDimension::Texture2D};
    TextureFormat format{TextureFormat::RGBA16Float};
    /// A fixed extent is width, height and depth; a cube's faces are square and its depth is 1.
    std::variant<FrameRelative, std::array<u32, 3>> extent{FrameRelative{}};
    TextureLifetime lifetime{TextureLifetime::Frame};
    /// The caller reads it after the frame, which counts as a read.
    bool exported{false};
};

struct GraphColorAttachment {
    u32 location{};
    GraphTexture texture;
    program::ProgramAttachmentLoadOperation load{program::ProgramAttachmentLoadOperation::Clear};
    /// The texture format's component class selects the member, as in `ProgramColorTargetBinding`.
    VernonClearColor clear{{0.0F, 0.0F, 0.0F, 0.0F}};
};

struct GraphDepthAttachment {
    GraphTexture texture;
    program::ProgramAttachmentLoadOperation load{program::ProgramAttachmentLoadOperation::Clear};
};

/// Binds the initial values of one per-draw parameter group, which every draw's sets override. `prefix` is the pass's
/// export prefix, `<label>.`.
using PlaceholderBinder = std::function<Result<Unit, std::string>(
    program::ProgramBindingSet &bindings, const program::ProgramExecutable &program, const std::string &prefix)>;

enum class GraphPassKind : u8 {
    Compute,
    /// Graphics; draws what `RenderGraph::record` gives it every frame.
    Recorded,
    /// Graphics; draws `GraphPassDesc::vertices` vertices without vertex input.
    Bound,
};

struct GraphPassDesc {
    /// Also the prefix under which the pass's parameters are exported, so it must be unique.
    std::string label;
    FrameStage stage{};
    std::string program;
    Option<program::ProgramVariant> variant;
    GraphPassKind kind{GraphPassKind::Compute};
    u32 vertices{};
};

struct FramePassTelemetry {
    std::string pass;
    program::ProgramGraphicsTelemetry counts;
    /// A recorded pass's `record`s since the graph compiled, each of which Runtime validates again.
    u64 recording_records{};
};

/// Device time of one graphics pass, or of a run of consecutive compute passes: the Runtime times scopes by canonical
/// node and does not report which canonical nodes each compute pass became. Nanoseconds since the frame's first pass
/// began.
struct FramePassTiming {
    std::vector<std::string> passes;
    u64 begin_nanoseconds{};
    u64 end_nanoseconds{};
};

struct FrameTimings {
    u64 frame{};
    /// In execution order.
    std::vector<FramePassTiming> spans;

    /// The span covering `pass`, or null when the frame has no such pass.
    const FramePassTiming *find(std::string_view pass) const;
};

struct RenderGraphTelemetry {
    /// The graphics passes of the last invoked frame that report draw telemetry, in execution order.
    std::vector<FramePassTelemetry> passes;
    /// The newest frame that finished on the device, which is frame f - frames_in_flight once frame f is invoked. None
    /// until a frame finishes, and on devices that cannot time passes.
    Option<FrameTimings> timings;

    Option<FramePassTelemetry> pass(std::string_view label) const;
};

/// The wall time the render graphs of the process have blocked so far waiting for the frame they invoke into to
/// retire on the device, in nanoseconds. A frame's host cost is its duration less the waiting it adds.
u64 frameRetireWaitNanoseconds();

class RenderGraph;
class RenderGraphBuilder;

/// Declares one pass's parameters and attachments. Every parameter of the pass's Program is declared exactly once;
/// mistakes are reported when the graph compiles.
class PassBuilder {
public:
    GraphPass pass() const { return pass_; }
    /// The access, sampled or storage, read, write or read-write, is the Program parameter's.
    PassBuilder &texture(std::string parameter, GraphTexture texture);
    PassBuilder &sampler(std::string parameter, const SamplerDescriptor3D &descriptor);
    /// Zero until `RenderGraph::setValue` sets it.
    PassBuilder &value(std::string parameter);
    /// A Tensor bound to `initial` until `RenderGraph::setBuffer` replaces it. The Runtime orders the passes after a
    /// dispatch behind the buffers it writes, but a pass does not otherwise order against another's buffers.
    PassBuilder &buffer(std::string parameter, program::ProgramBufferBinding initial);
    /// Every parameter under `prefix`, which ends in '.'. Without a binder they must be values, which start at zero.
    PassBuilder &perDraw(std::string prefix, PlaceholderBinder binder = {});
    PassBuilder &color(const GraphColorAttachment &attachment);
    PassBuilder &depth(const GraphDepthAttachment &attachment);

private:
    friend class RenderGraphBuilder;
    PassBuilder(RenderGraphBuilder &builder, GraphPass pass) : builder_(&builder), pass_(pass) {}
    template <typename Add> PassBuilder &declare(Add &&add);

    RenderGraphBuilder *builder_;
    GraphPass pass_;
};

class RenderGraphBuilder {
public:
    RenderGraphBuilder();
    RenderGraphBuilder(const RenderGraphBuilder &) = delete;
    RenderGraphBuilder &operator=(const RenderGraphBuilder &) = delete;
    ~RenderGraphBuilder();

    GraphTexture createTexture(GraphTextureDesc desc);
    /// A 2D or cube texture the caller supplies every frame through `RenderGraph::provide`.
    GraphTexture importTexture(std::string name, TextureDimension dimension, TextureFormat format);
    PassBuilder addPass(GraphPassDesc desc);
    /// Orders, checks and links the passes, creates the textures for `extent` and binds every parameter. It consumes
    /// the declarations, so the builder and its pass builders must not be used afterwards.
    Result<std::unique_ptr<RenderGraph>, std::string> compile(std::array<u32, 2> extent) &&;

private:
    friend class PassBuilder;
    friend class RenderGraph;
    struct Declarations;
    std::unique_ptr<Declarations> declarations_;
};

/// One linked frame of declared passes. Images are bound, not linked, so execution follows the pass order and the
/// Runtime derives the barriers between passes that share an image.
class RenderGraph {
public:
    static constexpr usize frames_in_flight = 2;

    RenderGraph(const RenderGraph &) = delete;
    RenderGraph &operator=(const RenderGraph &) = delete;
    ~RenderGraph();

    std::array<u32, 2> extent() const;
    /// Recreates the frame-relative textures and rebinds the parameters bound to them.
    Result<Unit, std::string> resize(std::array<u32, 2> extent);

    const std::string &label(GraphPass pass) const;
    /// The Program the pass's node instantiates.
    const program::ProgramExecutable &program(GraphPass pass) const;
    /// A pipeline of `program` for a recorded pass; `program` must conform to the pass's node.
    Result<std::shared_ptr<const program::ProgramGraphicsPipeline>, std::string>
    conform(GraphPass pass, const std::shared_ptr<program::ProgramExecutable> &program) const;
    Result<Unit, std::string> setValue(GraphPass pass, const std::string &parameter, const void *data, usize byte_size);
    Result<Unit, std::string> setValue(GraphPass pass, const std::string &parameter, const std::vector<u8> &bytes);
    Result<Unit, std::string> setBuffer(GraphPass pass, const std::string &parameter,
                                        const program::ProgramBufferBinding &buffer);
    /// Replaces the draws of a recorded pass, which every later frame draws until the next `record`; required before
    /// the first frame. Runtime validates a recording once per `record`, so record only when the draws change.
    Result<Unit, std::string> record(GraphPass pass, program::ProgramGraphicsRecording recording);
    /// `ProgramRecording::setDraw` of the pass's recording: draws whose values alone change need no `record`.
    Result<Unit, std::string> setDraw(GraphPass pass, usize command, program::ProgramIndexedDraw draw);
    /// `ProgramRecording::setInstanceCounts` of the pass's recording.
    Result<Unit, std::string> setInstanceCounts(GraphPass pass, const VernonRuntimeProviderDrawRecord *records,
                                                usize count);
    /// Required every frame for every imported texture.
    Result<Unit, std::string> provide(GraphTexture texture, const Texture2D &image);
    Result<Unit, std::string> provide(GraphTexture texture, const TextureCubeMap &image);
    /// A texture the graph owns. `resize` replaces a frame-relative one, which invalidates the reference.
    const TextureTrait &texture(GraphTexture texture) const;
    const Texture2D &texture2D(GraphTexture texture) const;

    /// Invokes the frame and returns once it is submitted. At most `frames_in_flight` frames are pending: frame f
    /// first waits for frame f - frames_in_flight and reports that frame's device failure.
    Result<Unit, std::string> invoke();
    /// Drops this frame's supplied imports, for a frame abandoned before `invoke`.
    void discard();
    /// Waits for every pending frame and reports the first that failed on the device.
    Result<Unit, std::string> finish();
    Result<Unit, std::string> validate() const;
    const RenderGraphTelemetry &telemetry() const;

private:
    friend class RenderGraphBuilder;
    struct State;
    explicit RenderGraph(std::unique_ptr<State> state);

    std::unique_ptr<State> state_;
};

} // namespace vernon::render

#endif
