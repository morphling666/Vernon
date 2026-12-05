#ifndef VERNON_PROGRAM_BINDING_H
#define VERNON_PROGRAM_BINDING_H

#include "backends/device_buffer.h"
#include "program/core/program_asset.h"

#include <Eigen/Eigen>
#include <VernonHal.h>

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

namespace vernon::program {

class ProgramGraphicsPipeline;
class ProgramInvocation;
class ProgramSealedBindingSet;

namespace binding_detail {
Result<Unit, std::string> validateParameterSlots(const std::vector<ProgramParameter> &parameters);

// A reference names its resource only to the runtime of the resource's own device, so these reject a resource of
// any other device.
Result<VernonRuntimeProviderResourceReference, std::string>
referenceBuffer(VernonRuntimeContext *runtime, const VernonHalBuffer *buffer, u64 offset, u64 size);
Result<VernonRuntimeProviderResourceReference, std::string> referenceImageView(VernonRuntimeContext *runtime,
                                                                               const VernonHalImageView *view);
Result<VernonRuntimeProviderResourceReference, std::string> referenceSampler(VernonRuntimeContext *runtime,
                                                                             const VernonHalSampler *sampler);
} // namespace binding_detail

struct ProgramBufferBinding {
    const VernonHalBuffer *buffer{};
    VernonDataType dtype{VERNON_DATA_F32};
    VernonValueAccess access{VERNON_ACCESS_READ};
    std::vector<u64> shape;
    std::vector<i64> byte_strides;
    usize byte_offset{};
    usize byte_size{};
    std::shared_ptr<void> retained_resource;
};

struct ProgramImageBinding {
    const VernonHalImageView *view{};
    VernonTextureDimension dimension{VERNON_TEXTURE_2D};
    std::shared_ptr<void> retained_resource;
};

struct ProgramSamplerBinding {
    const VernonHalSampler *sampler{};
    std::shared_ptr<void> retained_resource;
};

/// Binds `buffer` from `byte_offset` on as a dense row-major tensor of 4-byte `dtype` elements. The tensor must fit
/// in the buffer.
ProgramBufferBinding table(const std::shared_ptr<backend::DeviceBuffer> &buffer, VernonDataType dtype,
                           std::vector<u64> shape, usize byte_offset = 0,
                           VernonValueAccess access = VERNON_ACCESS_READ);

class ProgramBindingSet {
public:
    explicit ProgramBindingSet(std::shared_ptr<ProgramExecutable> program);
    ProgramBindingSet(const ProgramBindingSet &) = delete;
    ProgramBindingSet &operator=(const ProgramBindingSet &) = delete;
    ~ProgramBindingSet();

    Result<Unit, std::string> bind(const std::string &name, const ProgramTensor &tensor);
    Result<Unit, std::string> bind(const std::string &name, const ProgramTensorView &tensor);
    Result<Unit, std::string> bind(const std::string &name, const ProgramBufferBinding &buffer);
    Result<Unit, std::string> bind(const std::string &name, const ProgramImageBinding &image);
    Result<Unit, std::string> bind(const std::string &name, const ProgramSamplerBinding &sampler);
    /// Rebinds a parameter bound to a Tensor view to another view, such as host storage that grew; on failure it
    /// keeps the view it had.
    Result<Unit, std::string> update(const std::string &name, const ProgramTensorView &tensor);
    /// Rebinds a parameter bound to a buffer to another buffer or range; on a rejected binding it keeps the one it had.
    Result<Unit, std::string> update(const std::string &name, const ProgramBufferBinding &buffer);
    Result<Unit, std::string> update(const std::string &name, const ProgramImageBinding &image);
    Result<Unit, std::string> update(const std::string &name, const ProgramSamplerBinding &sampler);

    /// Binds a Value parameter, typically a Struct, from bytes packed in its reflected canonical `value_layout`.
    Result<Unit, std::string> bindValue(const std::string &name, const void *data, usize byte_size);
    Result<Unit, std::string> updateValue(const std::string &name, const void *data, usize byte_size);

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

    Result<Unit, std::string> validate() const;

    /// Snapshots every bound parameter into an immutable set for `pipeline`, whose `program()` must be this set's
    /// Program. Later binds and updates do not change the sealed set.
    Result<std::shared_ptr<const ProgramSealedBindingSet>, std::string>
    seal(std::shared_ptr<const ProgramGraphicsPipeline> pipeline) const;

private:
    friend class ProgramInvocation;
    friend class ProgramRecording;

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

    struct BindingRecord {
        VernonProgramArgument argument{};
        std::vector<u64> shape;
        std::vector<i64> strides;
        std::vector<std::max_align_t> host_value;
        bool reflected_value_layout{};
        const void *external_host_data{};
        std::shared_ptr<std::vector<std::max_align_t>> retained_tensor;
        std::vector<std::shared_ptr<void>> retained_resources;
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
    Result<Unit, std::string> validateMutation() const;

    std::shared_ptr<ProgramExecutable> program_;
    backend::SharedDeviceRuntime runtime_state_;
    VernonRuntimeContext *runtime_{};
    std::vector<const ProgramParameter *> parameters_by_slot_;
    std::vector<std::optional<BindingRecord>> bindings_;
    usize bound_count_{};
    std::string initialization_error_;
};

} // namespace vernon::program

#endif
