#ifndef VERNON_PROGRAM_ASSET_H
#define VERNON_PROGRAM_ASSET_H

#include "backends/device_runtime.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <VernonRuntime.h>

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace vernon::program {

struct ProgramGraphState;

struct ProgramValuePathComponent {
    std::string field;
    Option<u64> index;
};

struct ProgramValueLeaf {
    std::vector<ProgramValuePathComponent> path;
    VernonDataType dtype{VERNON_DATA_U8};
    u32 scalar_count{};
    u32 byte_offset{};
    std::vector<u64> shape;
};

/// Canonical host layout of one Tensor-kind parameter, the bytes `ProgramBindingSet::bindValue` accepts.
struct ProgramValueLayout {
    u32 byte_size{};
    u32 alignment{};
    std::string layout_hash;
    std::vector<ProgramValueLeaf> leaves;

    /// A Struct or Tuple Value, as opposed to one scalar or Tensor cell type.
    bool structured() const { return leaves.size() != 1 || !leaves.front().path.empty(); }
};

struct ProgramParameter {
    u32 slot{};
    std::string name;
    VernonProgramArgumentKind kind{};
    VernonDataType dtype{VERNON_DATA_U8};
    VernonValueAccess access{};
    std::vector<u64> static_shape;
    std::optional<VernonProgramImageConstraintView> image_constraint;
    ProgramValueLayout value_layout;
    // Points into the executable's reflection; valid while the owning ProgramExecutable lives.
    VernonValueLayoutView element_layout{};
};

/// Canonical type identity of a type-valued specialization, `<module>:<Class>` or a scalar type name.
struct ProgramTypeValue {
    std::string identity;
};

class ProgramVariant {
public:
    Result<Unit, std::string> set(std::string name, bool value);
    Result<Unit, std::string> set(std::string name, i32 value);
    Result<Unit, std::string> set(std::string name, u32 value);
    Result<Unit, std::string> set(std::string name, f32 value);
    Result<Unit, std::string> set(std::string name, f64 value);
    Result<Unit, std::string> set(std::string name, ProgramTypeValue value);
    /// Selects the variant cooked for a `vd.format` specialization, a pipeline's color target format.
    Result<Unit, std::string> set(std::string name, VernonTextureFormat value);

private:
    friend class ProgramAsset;
    friend class ProgramGraph;
    using Value = std::variant<bool, i32, u32, f32, f64, ProgramTypeValue, VernonTextureFormat>;
    struct Entry {
        std::string name;
        VernonProgramSpecializationKind kind{};
        Value value;
    };

    Result<Unit, std::string> setValue(std::string name, VernonProgramSpecializationKind kind, Value value);
    // The returned specializations view this variant's strings; the variant must outlive them.
    std::vector<VernonProgramSpecialization> nativeSpecializations() const;
    std::vector<Entry> entries_;
};

class ProgramTensorView {
public:
    ProgramTensorView(const ProgramTensorView &) = default;
    ProgramTensorView &operator=(const ProgramTensorView &) = default;
    ProgramTensorView(ProgramTensorView &&) noexcept = default;
    ProgramTensorView &operator=(ProgramTensorView &&) noexcept = default;

    static ProgramTensorView host(const void *data, VernonDataType dtype, VernonValueAccess access,
                                  std::vector<u64> shape, std::vector<i64> byte_strides, usize byte_size,
                                  usize byte_offset = 0);

    VernonDataType dtype() const { return dtype_; }
    VernonValueAccess access() const { return access_; }
    const std::vector<u64> &shape() const { return shape_; }
    const std::vector<i64> &byteStrides() const { return byte_strides_; }
    usize byteOffset() const { return byte_offset_; }
    usize byteSize() const { return byte_size_; }

private:
    friend class ProgramBindingSet;
    friend class ProgramPullback;
    friend class ProgramTensor;
    ProgramTensorView(const void *host_data, VernonDataType dtype, VernonValueAccess access, std::vector<u64> shape,
                      std::vector<i64> byte_strides, usize byte_offset, usize byte_size);

    const void *host_data_{};
    VernonDataType dtype_{};
    VernonValueAccess access_{};
    std::vector<u64> shape_;
    std::vector<i64> byte_strides_;
    usize byte_offset_{};
    usize byte_size_{};
};

class ProgramTensor {
public:
    ProgramTensor(const ProgramTensor &) = delete;
    ProgramTensor &operator=(const ProgramTensor &) = delete;
    ProgramTensor(ProgramTensor &&) noexcept = default;
    ProgramTensor &operator=(ProgramTensor &&) noexcept = default;
    ~ProgramTensor() = default;

    VernonDataType dtype() const { return dtype_; }
    VernonValueAccess access() const { return access_; }
    const std::vector<u64> &shape() const { return shape_; }
    const std::vector<i64> &byteStrides() const { return byte_strides_; }
    usize byteSize() const { return byte_size_; }
    ProgramTensorView view() const;
    Result<Unit, std::string> upload(const void *data, usize size, usize byte_offset = 0);
    Result<Unit, std::string> download(void *data, usize size, usize byte_offset = 0) const;

private:
    friend class ProgramExecutable;
    friend class ProgramBindingSet;
    ProgramTensor(backend::SharedDeviceRuntime runtime, VernonDataType dtype, VernonValueAccess access,
                  std::vector<u64> shape, std::vector<i64> byte_strides, usize byte_size);

    backend::SharedDeviceRuntime runtime_;
    std::shared_ptr<std::vector<std::max_align_t>> storage_;
    VernonDataType dtype_{};
    VernonValueAccess access_{};
    std::vector<u64> shape_;
    std::vector<i64> byte_strides_;
    usize byte_size_{};
};

class ProgramExecutable {
public:
    ProgramExecutable(const ProgramExecutable &) = delete;
    ProgramExecutable &operator=(const ProgramExecutable &) = delete;
    ~ProgramExecutable();

    VernonProgramExecutable *native() const { return executable_; }
    VernonRuntimeBackend backend() const { return runtime_->backend(); }
    /// The HAL device the executable runs on, whose buffers its device Tensors bind.
    VernonHalDevice *device() const { return runtime_->device(); }
    const std::vector<ProgramParameter> &parameters() const { return parameters_; }
    const ProgramParameter *findParameter(const std::string &name) const;
    usize graphicsNodeCount() const { return graphics_controls_.size(); }
    const VernonProgramGraphicsControlsView *graphicsControls(usize index = 0) const;

    Result<ProgramTensor, std::string> createTensor(const std::string &parameter, std::vector<u64> shape,
                                                    const void *initial_data = nullptr, usize initial_size = 0) const;
    Result<ProgramTensor, std::string> createTensor(VernonDataType dtype, std::vector<u64> shape,
                                                    VernonValueAccess access, const void *initial_data = nullptr,
                                                    usize initial_size = 0) const;

private:
    friend class ProgramAsset;
    friend class ProgramBindingSet;
    friend class ProgramGraph;
    friend class ProgramGraphicsPipeline;
    friend class ProgramInvocation;
    friend class ProgramSchedule;
    friend class ProgramVjpSchedule;
    ProgramExecutable(backend::SharedDeviceRuntime runtime, VernonProgramExecutable *executable,
                      std::vector<ProgramParameter> parameters,
                      std::vector<VernonProgramGraphicsControlsView> graphics_controls,
                      std::shared_ptr<ProgramGraphState> graph_state = {});
    static Result<std::shared_ptr<ProgramExecutable>, std::string>
    create(backend::SharedDeviceRuntime runtime, VernonProgramExecutable *executable,
           std::shared_ptr<ProgramGraphState> graph_state = {});

    backend::SharedDeviceRuntime runtime_;
    VernonProgramExecutable *executable_{};
    std::vector<ProgramParameter> parameters_;
    std::vector<VernonProgramGraphicsControlsView> graphics_controls_;
    std::shared_ptr<ProgramGraphState> graph_state_;
};

class ProgramAsset {
public:
    ProgramAsset(std::string id, backend::SharedDeviceRuntime runtime, VernonProgramBundle *bundle);
    ProgramAsset(const ProgramAsset &) = delete;
    ProgramAsset &operator=(const ProgramAsset &) = delete;
    ~ProgramAsset();

    const std::string &id() const { return id_; }
    VernonRuntimeBackend backend() const { return runtime_->backend(); }
    Result<std::shared_ptr<ProgramExecutable>, std::string> resolve() const;
    Result<std::shared_ptr<ProgramExecutable>, std::string> resolve(const ProgramVariant &variant) const;

private:
    friend class ProgramGraph;
    Result<std::shared_ptr<ProgramExecutable>, std::string> resolve(const VernonProgramVariantSelector *selector) const;

    std::string id_;
    backend::SharedDeviceRuntime runtime_;
    VernonProgramBundle *bundle_{};
};

} // namespace vernon::program

#endif
