#include "render/frame/debug_draw.h"

#include "render/frame/device_buffer.h"
#include "render/frame/frame_values.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace vernon::render {
namespace {

constexpr const char *debug_lines_program = "pipelines/editor/debug_lines";
constexpr const char *vertices_parameter = "lines.vertices";
// debug.py's VERTEX_FLOATS: position (3), depth test (1), color (4).
constexpr u64 vertex_floats = 8;

} // namespace

DebugDraw::DebugDraw() = default;
DebugDraw::~DebugDraw() = default;

void DebugDraw::line(const Eigen::Vector3d &from, const Eigen::Vector3d &to, const DebugColor &color,
                     DebugDepth depth) {
    lines_.push_back({from, to, color, depth});
}

void DebugDraw::box(const Eigen::AlignedBox3f &bounds, const ProxyTransform &transform, const DebugColor &color,
                    DebugDepth depth) {
    std::array<Eigen::Vector3d, 8> corners;
    for (u32 corner = 0; corner < corners.size(); ++corner) {
        const Eigen::Vector3f local((corner & 1U) != 0 ? bounds.max().x() : bounds.min().x(),
                                    (corner & 2U) != 0 ? bounds.max().y() : bounds.min().y(),
                                    (corner & 4U) != 0 ? bounds.max().z() : bounds.min().z());
        corners[corner] =
            transform.translation + (transform.rotation * local.cwiseProduct(transform.scale)).cast<f64>();
    }
    // Corners are numbered by their bits (x, y, z); an edge joins two corners that differ in one bit.
    for (u32 corner = 0; corner < corners.size(); ++corner) {
        for (const u32 axis : {1U, 2U, 4U}) {
            if ((corner & axis) == 0) {
                line(corners[corner], corners[corner | axis], color, depth);
            }
        }
    }
}

void DebugDraw::sphere(const Eigen::Vector3d &center, f64 radius, const DebugColor &color, DebugDepth depth,
                       u32 segments) {
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
        const Eigen::Vector3d u = Eigen::Vector3d::Unit((axis + 1) % 3) * radius;
        const Eigen::Vector3d v = Eigen::Vector3d::Unit((axis + 2) % 3) * radius;
        const auto point = [&](u32 segment) {
            const f64 angle = 2.0 * EIGEN_PI * static_cast<f64>(segment) / static_cast<f64>(segments);
            return center + (u * std::cos(angle)) + (v * std::sin(angle));
        };
        for (u32 segment = 0; segment < segments; ++segment) {
            line(point(segment), point(segment + 1), color, depth);
        }
    }
}

Result<Unit, std::string> DebugDraw::setup(RenderGraphBuilder &builder, const FrameTargets &targets) {
    auto placeholder = upload(std::vector<f32>(vertex_floats, 0.0F));
    if (!placeholder) {
        return Err(std::move(placeholder).unwrap_err());
    }
    placeholder_ = std::move(placeholder).unwrap();
    // Every frame's draw binds its own vertices over the placeholder.
    const PlaceholderBinder vertices = [this](program::ProgramBindingSet &bindings,
                                              const program::ProgramExecutable & /*program*/,
                                              const std::string &prefix) {
        return bindings.bind(prefix + vertices_parameter, table(placeholder_, VERNON_DATA_F32, {1, vertex_floats}));
    };
    pass_ = builder.addPass({"debug_lines", FrameStage::Overlay, debug_lines_program, none, GraphPassKind::Recorded})
                .perDraw("lines.", vertices)
                .value("view")
                .texture("scene_depth", targets.scene_depth)
                .color({0, targets.display, program::ProgramAttachmentLoadOperation::Preserve})
                .pass();
    return Ok(unit);
}

Result<Unit, std::string> DebugDraw::linked(RenderGraph &graph) {
    auto conformed = conformProgram(graph, pass_, debug_lines_program, none);
    if (!conformed) {
        return Err(std::move(conformed).unwrap_err());
    }
    program_ = std::move(conformed.unwrap().program);
    pipeline_ = std::move(conformed.unwrap().pipeline);
    return Ok(unit);
}

Result<Unit, std::string> DebugDraw::prepare(RenderGraph &graph, const FrameInputs &inputs) {
    const std::vector<Line> lines = std::exchange(lines_, {});
    for (usize index = 0; index < lines.size(); ++index) {
        const Line &line = lines[index];
        if (!line.from.allFinite() || !line.to.allFinite()) {
            return Err("debug line " + std::to_string(index) + " has a non-finite end");
        }
        if (!std::all_of(line.color.begin(), line.color.end(), inUnitRange)) {
            return Err("debug line " + std::to_string(index) + " has a color channel outside [0, 1]");
        }
    }
    auto updated = setStruct(graph, {pass_}, "view", {{"view_projection", rowMajor(inputs.view.viewProjection())}});
    if (!updated) {
        return updated;
    }
    auto recording = record(lines, inputs.view.position);
    if (!recording) {
        return Err(std::move(recording).unwrap_err());
    }
    return graph.record(pass_, std::move(recording).unwrap());
}

Result<program::ProgramGraphicsRecording, std::string> DebugDraw::record(const std::vector<Line> &lines,
                                                                         const Eigen::Vector3d &camera) const {
    program::ProgramGraphicsRecording recording;
    if (lines.empty()) {
        return Ok(std::move(recording));
    }
    if (lines.size() > std::numeric_limits<u32>::max() / 2) {
        return Err("debug draw takes at most " + std::to_string(std::numeric_limits<u32>::max() / 2) +
                   " lines per frame");
    }
    // Camera-relative in f64 first, so planet-scale positions keep their precision near the camera.
    std::vector<f32> vertices;
    vertices.reserve(lines.size() * 2 * vertex_floats);
    for (const Line &line : lines) {
        for (const Eigen::Vector3d &end : {line.from, line.to}) {
            const Eigen::Vector3f relative = (end - camera).cast<f32>();
            vertices.insert(vertices.end(),
                            {relative.x(), relative.y(), relative.z(), line.depth == DebugDepth::Tested ? 1.0F : 0.0F});
            vertices.insert(vertices.end(), line.color.begin(), line.color.end());
        }
    }
    // A new buffer every frame: the set retains it until the frames that read it retire.
    auto buffer = upload(vertices);
    if (!buffer) {
        return Err(std::move(buffer).unwrap_err());
    }
    const u64 vertex_count = lines.size() * 2;
    program::ProgramBindingSet set(program_);
    auto bound = set.bind(vertices_parameter, table(buffer.unwrap(), VERNON_DATA_F32, {vertex_count, vertex_floats}));
    if (!bound) {
        return Err(std::move(bound).unwrap_err());
    }
    auto sealed = set.seal(pipeline_);
    if (!sealed) {
        return Err(std::move(sealed).unwrap_err());
    }
    recording.bindPipeline(pipeline_);
    recording.bindSet(std::move(sealed).unwrap());
    recording.draw({static_cast<u32>(vertex_count)});
    return Ok(std::move(recording));
}

} // namespace vernon::render
