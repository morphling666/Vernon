#ifndef VERNON_PROGRAM_BINDING_H
#define VERNON_PROGRAM_BINDING_H

#include "program/program_asset.h"
#include "render/renderer.h"
#include "render/texture.h"

#include <Eigen/Eigen>

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

namespace vernon::program {

namespace binding_detail {
Result<Unit, std::string> validateParameterSlots(const std::vector<ProgramParameter> &parameters);
}

class ProgramBindingSet {
public:
    struct SamplerResource;

    explicit ProgramBindingSet(std::shared_ptr<ProgramExecutable> program);
    ProgramBindingSet(const ProgramBindingSet &) = delete;
    ProgramBindingSet &operator=(const ProgramBindingSet &) = delete;
    ~ProgramBindingSet();

    Result<Unit, std::string> bind(const std::string &name, const ProgramTensor &tensor);
    Result<Unit, std::string> bind(const std::string &name, const ProgramTensorView &tensor);
    Result<Unit, std::string> bind(const std::string &name, const render::StreamBufferObject &buffer);
    Result<Unit, std::string> bind(const std::string &name, const render::Texture2D &texture);
    Result<Unit, std::string> bind(const std::string &name, const render::Texture3D &texture);
    Result<Unit, std::string> bind(const std::string &name, const render::TextureCubeMap &texture);
    Result<Unit, std::string> bind(const std::string &name, const render::SamplerDescriptor2D &sampler);
    Result<Unit, std::string> bind(const std::string &name, const render::SamplerDescriptor3D &sampler);

    template <typename Scalar, std::enable_if_t<std::is_same_v<Scalar, bool> || std::is_same_v<Scalar, i32> ||
                                                    std::is_same_v<Scalar, u32> || std::is_same_v<Scalar, f32> ||
                                                    std::is_same_v<Scalar, f64>,
                                                int> = 0>
    Result<Unit, std::string> bind(const std::string &name, Scalar value) {
        return bindOwnedValue(name, &value, scalarDataType<Scalar>(), {}, {}, sizeof(Scalar), false);
    }

    template <typename Derived>
    Result<Unit, std::string> bind(const std::string &name, const Eigen::PlainObjectBase<Derived> &matrix) {
        return bindMatrix(name, matrix, false);
    }

    Result<Unit, std::string> update(const std::string &name, const render::Texture2D &texture);
    Result<Unit, std::string> update(const std::string &name, const render::Texture3D &texture);
    Result<Unit, std::string> update(const std::string &name, const render::TextureCubeMap &texture);
    Result<Unit, std::string> update(const std::string &name, const render::SamplerDescriptor2D &sampler);
    Result<Unit, std::string> update(const std::string &name, const render::SamplerDescriptor3D &sampler);

    template <typename Scalar, std::enable_if_t<std::is_same_v<Scalar, bool> || std::is_same_v<Scalar, i32> ||
                                                    std::is_same_v<Scalar, u32> || std::is_same_v<Scalar, f32> ||
                                                    std::is_same_v<Scalar, f64>,
                                                int> = 0>
    Result<Unit, std::string> update(const std::string &name, Scalar value) {
        return bindOwnedValue(name, &value, scalarDataType<Scalar>(), {}, {}, sizeof(Scalar), true);
    }

    template <typename Derived>
    Result<Unit, std::string> update(const std::string &name, const Eigen::PlainObjectBase<Derived> &matrix) {
        return bindMatrix(name, matrix, true);
    }

    Result<Unit, std::string> indices(const render::IndexBufferObject &buffer);
    Result<Unit, std::string> validate() const;

private:
    friend class ProgramInvocation;

    template <typename Scalar> static constexpr VernonDataType scalarDataType() {
        if constexpr (std::is_same_v<Scalar, bool>) {
            return VERNON_DATA_BOOL;
        } else if constexpr (std::is_same_v<Scalar, i32>) {
            return VERNON_DATA_I32;
        } else if constexpr (std::is_same_v<Scalar, u32>) {
            return VERNON_DATA_U32;
        } else if constexpr (std::is_same_v<Scalar, f32>) {
            return VERNON_DATA_F32;
        } else {
            return VERNON_DATA_F64;
        }
    }

    template <typename Derived>
    Result<Unit, std::string> bindMatrix(const std::string &name, const Eigen::PlainObjectBase<Derived> &matrix,
                                         bool update_value) {
        static_assert(std::is_same_v<typename Derived::Scalar, float>, "Program Eigen bindings require float");
        const auto &value = matrix.derived();
        const i64 row_stride =
            static_cast<i64>((Derived::IsRowMajor ? value.outerStride() : value.innerStride()) * sizeof(float));
        const i64 column_stride =
            static_cast<i64>((Derived::IsRowMajor ? value.innerStride() : value.outerStride()) * sizeof(float));
        const usize byte_size = value.size() == 0
                                    ? 0
                                    : static_cast<usize>(((value.rows() - 1) * row_stride) +
                                                         ((value.cols() - 1) * column_stride) + sizeof(float));
        return bindOwnedValue(name, value.data(), VERNON_DATA_F32,
                              {static_cast<u64>(value.rows()), static_cast<u64>(value.cols())},
                              {row_stride, column_stride}, byte_size, update_value);
    }

    struct BindingIdentity {
        const void *owner{};
        u64 revision{};
    };

    struct BindingRecord {
        VernonProgramArgument argument{};
        BindingIdentity identity{};
        std::vector<u64> shape;
        std::vector<i64> strides;
        std::vector<std::max_align_t> host_value;
        const void *external_host_data{};
        std::shared_ptr<std::vector<std::max_align_t>> retained_tensor;
        render::StreamBufferObject stream_buffer;
        std::variant<std::monostate, render::Texture2D, render::Texture3D, render::TextureCubeMap> texture;
        std::shared_ptr<SamplerResource> sampler;
        std::variant<std::monostate, render::SamplerDescriptor2D, render::SamplerDescriptor3D> sampler_descriptor;
    };

    struct InvocationArgument {
        VernonProgramArgument argument{};
        BindingIdentity identity{};
    };

    Result<Unit, std::string> bindOwnedValue(const std::string &name, const void *data, VernonDataType dtype,
                                             std::vector<u64> shape, std::vector<i64> byte_strides, usize byte_size,
                                             bool update_value);
    Result<Unit, std::string> bindTensor(const ProgramParameter &parameter, const ProgramTensorView &tensor,
                                         bool allow_leading_dimension = false);
    Result<Unit, std::string> validateParameter(const ProgramParameter &parameter, VernonProgramArgumentKind kind,
                                                VernonDataType dtype, VernonValueAccess access,
                                                const std::vector<u64> &shape,
                                                bool allow_leading_dimension = false) const;
    template <typename TextureT>
    Result<Unit, std::string> bindTexture(const std::string &name, const TextureT &texture);
    template <typename TextureT>
    Result<Unit, std::string> updateTexture(const std::string &name, const TextureT &texture);
    template <i32 SamplerDim>
    Result<Unit, std::string> bindSampler(const std::string &name, const render::SamplerDescriptor<SamplerDim> &sampler,
                                          bool replace);
    Result<Unit, std::string> validateMutation() const;

    std::shared_ptr<ProgramExecutable> program_;
    SharedProgramRuntime runtime_state_;
    VernonRuntimeContext *runtime_{};
    VernonProgramInstance *instance_{};
    std::vector<const ProgramParameter *> parameters_by_slot_;
    std::vector<std::optional<BindingRecord>> bindings_;
    usize bound_count_{};
    render::IndexBufferObject index_buffer_;
    usize index_byte_size_{};
    u32 index_count_{};
    std::string initialization_error_;
};

class ProgramInvocation {
public:
    explicit ProgramInvocation(const ProgramBindingSet &bindings);
    ProgramInvocation(const ProgramInvocation &) = delete;
    ProgramInvocation &operator=(const ProgramInvocation &) = delete;

    Result<Unit, std::string> target(u32 location, const render::Texture2D &texture);
    Result<Unit, std::string> setIndexRange(u32 count, usize byte_offset = 0);
    void setTopology(VernonPrimitiveTopology topology) { topology_ = topology; }
    void setComputeGrid(u32 x, u32 y = 1, u32 z = 1) { grid_ = {x, y, z}; }
    void setVertexCount(u32 count) { vertex_count_ = count; }
    void setInstanceCount(u32 count) { instance_count_ = count; }
    Result<Unit, std::string> invoke();

private:
    struct TargetRecord {
        render::Texture2D texture;
        VernonColorAttachment attachment{};
        std::array<u32, 2> extent{};
    };

    Result<std::vector<ProgramBindingSet::InvocationArgument>, std::string> invocationArguments();

    const ProgramBindingSet &bindings_;
    std::vector<TargetRecord> targets_;
    VernonIndexBinding index_{};
    usize index_byte_size_{};
    VernonPrimitiveTopology topology_{VERNON_TOPOLOGY_TRIANGLE_LIST};
    std::array<u32, 3> grid_{1, 1, 1};
    u32 vertex_count_{};
    u32 instance_count_{1};
};

} // namespace vernon::program

#endif
