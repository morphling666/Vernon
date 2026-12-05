#include "render/frame/frame_values.h"

#include "asset/asset_service.h"

#include <algorithm>
#include <cstring>

namespace vernon::render {
namespace {

using RowMajor4f = Eigen::Matrix<f32, 4, 4, Eigen::RowMajor>;

} // namespace

Result<std::vector<u8>, std::string> packStruct(const program::ProgramParameter &parameter,
                                                const StructFields &fields) {
    std::vector<u8> bytes(parameter.value_layout.byte_size);
    usize used = 0;
    for (const program::ProgramValueLeaf &leaf : parameter.value_layout.leaves) {
        if (leaf.path.size() != 1 || leaf.path.front().index) {
            return Err("parameter '" + parameter.name + "' has a nested field the frame does not pack");
        }
        const std::string &name = leaf.path.front().field;
        const auto field =
            std::find_if(fields.begin(), fields.end(), [&](const auto &entry) { return entry.first == name; });
        if (field == fields.end() || field->second.size() != leaf.scalar_count) {
            return Err("parameter '" + parameter.name + "." + name + "' does not match the frame's constants");
        }
        ++used;
        for (u32 index = 0; index < leaf.scalar_count; ++index) {
            u8 *target = bytes.data() + leaf.byte_offset + (index * 4);
            if (leaf.dtype == VERNON_DATA_F32) {
                const auto value = static_cast<f32>(field->second[index]);
                std::memcpy(target, &value, sizeof(value));
            } else if (leaf.dtype == VERNON_DATA_U32) {
                const auto value = static_cast<u32>(field->second[index]);
                std::memcpy(target, &value, sizeof(value));
            } else if (leaf.dtype == VERNON_DATA_I32) {
                const auto value = static_cast<i32>(field->second[index]);
                std::memcpy(target, &value, sizeof(value));
            } else {
                return Err("parameter '" + parameter.name + "." + name + "' has a scalar type the frame does not pack");
            }
        }
    }
    if (used != fields.size()) {
        return Err("parameter '" + parameter.name + "' lacks a field the frame packs");
    }
    return Ok(std::move(bytes));
}

Result<Unit, std::string> setStruct(RenderGraph &graph, std::initializer_list<GraphPass> passes,
                                    const std::string &parameter, const StructFields &fields) {
    for (const GraphPass pass : passes) {
        const program::ProgramParameter *reflected = graph.program(pass).findParameter(parameter);
        if (reflected == nullptr) {
            return Err("pass " + graph.label(pass) + " has no parameter '" + parameter + "'");
        }
        auto packed = packStruct(*reflected, fields);
        if (!packed) {
            return Err("pass " + graph.label(pass) + ": " + packed.unwrap_err());
        }
        auto updated = graph.setValue(pass, parameter, packed.unwrap());
        if (!updated) {
            return updated;
        }
    }
    return Ok(unit);
}

GraphPassDesc fullscreenPass(std::string label, FrameStage stage, std::string program,
                             Option<program::ProgramVariant> variant) {
    return {std::move(label), stage, std::move(program), std::move(variant), GraphPassKind::Bound, 3};
}

Result<ConformedProgram, std::string> conformProgram(const RenderGraph &graph, GraphPass pass, const std::string &id,
                                                     const Option<program::ProgramVariant> &variant) {
    auto asset = asset::AssetService::load<program::ProgramAsset>(id);
    if (!asset) {
        return Err("frame needs Program " + id + ": " + asset.unwrap_err());
    }
    auto program = variant ? asset.unwrap()->resolve(*variant) : asset.unwrap()->resolve();
    if (!program) {
        return Err("Program " + id + " does not resolve: " + program.unwrap_err());
    }
    auto pipeline = graph.conform(pass, program.unwrap());
    if (!pipeline) {
        return Err("Program " + id + " does not conform to pass " + graph.label(pass) + ": " + pipeline.unwrap_err());
    }
    return Ok(ConformedProgram{std::move(program).unwrap(), std::move(pipeline).unwrap()});
}

std::vector<f64> rowMajor(const Eigen::Matrix4f &matrix) {
    const RowMajor4f row_major = matrix;
    return {row_major.data(), row_major.data() + 16};
}

std::vector<f64> paddedRowMajor(const Eigen::Matrix3f &linear) {
    Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
    matrix.topLeftCorner<3, 3>() = linear;
    return rowMajor(matrix);
}

std::pair<std::vector<f64>, std::vector<f64>> splitHighLow(const Eigen::Vector3d &position) {
    std::vector<f64> high(4, 0.0);
    std::vector<f64> low(4, 0.0);
    for (u32 axis = 0; axis < 3; ++axis) {
        const auto rounded = static_cast<f32>(position[axis]);
        high[axis] = rounded;
        low[axis] = static_cast<f32>(position[axis] - static_cast<f64>(rounded));
    }
    return {std::move(high), std::move(low)};
}

SamplerDescriptor3D clampedLinearSampler() {
    SamplerDescriptor3D descriptor;
    descriptor.address_modes.fill(SamplerAddressMode::ClampToEdge);
    descriptor.mipmap_mode = SamplerMipmapMode::Nearest;
    return descriptor;
}

} // namespace vernon::render
