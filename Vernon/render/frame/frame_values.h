#ifndef VERNON_RENDER_FRAME_VALUES_H
#define VERNON_RENDER_FRAME_VALUES_H

#include "program/core/program_asset.h"
#include "render/frame/render_graph.h"
#include "render/texture/texture_storage.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>

#include <initializer_list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace vernon::render {

/// Values per top-level field of a Struct, in row-major element order; f64 holds every u32 and f32 exactly.
using StructFields = std::vector<std::pair<std::string, std::vector<f64>>>;

/// Packs a Struct parameter in its reflected canonical layout.
Result<std::vector<u8>, std::string> packStruct(const program::ProgramParameter &parameter, const StructFields &fields);

/// Packs `fields` against each pass's own Program before setting it, since `RenderGraph::setValue` checks the byte
/// size only and Programs of one value may order its fields differently.
Result<Unit, std::string> setStruct(RenderGraph &graph, std::initializer_list<GraphPass> passes,
                                    const std::string &parameter, const StructFields &fields);

/// False for NaN.
inline bool inUnitRange(f32 value) { return value >= 0.0F && value <= 1.0F; }

/// A Bound pass of the single triangle the fullscreen Programs' vertex stages generate to cover the target.
GraphPassDesc fullscreenPass(std::string label, FrameStage stage, std::string program,
                             Option<program::ProgramVariant> variant = none);

/// A Program resolved and conformed to a recorded pass. The executable owns what it resolved, so the Program asset need
/// not stay loaded.
struct ConformedProgram {
    std::shared_ptr<program::ProgramExecutable> program;
    std::shared_ptr<const program::ProgramGraphicsPipeline> pipeline;
};

/// Program asset `id` resolved for `variant`, or for its default variant without one, and conformed to `pass`.
Result<ConformedProgram, std::string> conformProgram(const RenderGraph &graph, GraphPass pass, const std::string &id,
                                                     const Option<program::ProgramVariant> &variant);

/// Row-major elements.
std::vector<f64> rowMajor(const Eigen::Matrix4f &matrix);

/// A 3x3 matrix in the top-left of a 4x4 identity, row-major.
std::vector<f64> paddedRowMajor(const Eigen::Matrix3f &linear);

/// A 3-vector padded with a zero w, the layout of the Programs' vec4 fields that hold one.
template <typename Derived> std::vector<f64> xyz0(const Eigen::MatrixBase<Derived> &value) {
    return {static_cast<f64>(value.x()), static_cast<f64>(value.y()), static_cast<f64>(value.z()), 0.0};
}

/// f64 coordinates split so that `high + low` reproduces them to about 2^-48 relative error.
std::pair<std::vector<f64>, std::vector<f64>> splitHighLow(const Eigen::Vector3d &position);

/// Bilinear and clamped on every axis: a LUT's edge texels are its domain's ends, the aerial perspective volume's last
/// slice must not blend with its first, and bloom taps past an image's edge must not wrap to the other side.
SamplerDescriptor3D clampedLinearSampler();

} // namespace vernon::render

#endif
