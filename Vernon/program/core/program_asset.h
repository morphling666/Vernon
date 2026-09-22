#ifndef VERNON_PROGRAM_ASSET_H
#define VERNON_PROGRAM_ASSET_H

#include "program/core/program_runtime.h"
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

struct ProgramParameter {
    u32 slot{};
    std::string name;
    VernonProgramArgumentKind kind{};
    VernonDataType dtype{VERNON_DATA_U8};
    VernonValueAccess access{};
    std::vector<u64> static_shape;
    std::optional<VernonProgramImageConstraintView> image_constraint;
};

class ProgramVariant {
public:
    Result<Unit, std::string> set(std::string name, bool value);
    Result<Unit, std::string> set(std::string name, i32 value);
    Result<Unit, std::string> set(std::string name, u32 value);
    Result<Unit, std::string> set(std::string name, f32 value);
    Result<Unit, std::string> set(std::string name, f64 value);

private:
    friend class ProgramAsset;
    friend class ProgramGraph;
    using Value = std::variant<bool, i32, u32, f32, f64>;
    struct Entry {
        std::string name;
        VernonProgramSpecializationKind kind{};
        Value value;
    };

    Result<Unit, std::string> setValue(std::string name, VernonProgramSpecializationKind kind, Value value);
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
    ProgramTensor(SharedProgramRuntime runtime, VernonDataType dtype, VernonValueAccess access, std::vector<u64> shape,
                  std::vector<i64> byte_strides, usize byte_size);

    SharedProgramRuntime runtime_;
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
    friend class ProgramInvocation;
    ProgramExecutable(SharedProgramRuntime runtime, VernonProgramExecutable *executable,
                      std::vector<ProgramParameter> parameters,
                      std::vector<VernonProgramGraphicsControlsView> graphics_controls,
                      std::shared_ptr<ProgramGraphState> graph_state = {});
    static Result<std::shared_ptr<ProgramExecutable>, std::string>
    create(SharedProgramRuntime runtime, VernonProgramExecutable *executable,
           std::shared_ptr<ProgramGraphState> graph_state = {});

    SharedProgramRuntime runtime_;
    VernonProgramExecutable *executable_{};
    std::vector<ProgramParameter> parameters_;
    std::vector<VernonProgramGraphicsControlsView> graphics_controls_;
    std::shared_ptr<ProgramGraphState> graph_state_;
};

class ProgramAsset {
public:
    ProgramAsset(std::string id, SharedProgramRuntime runtime, VernonProgramBundle *bundle);
    ProgramAsset(const ProgramAsset &) = delete;
    ProgramAsset &operator=(const ProgramAsset &) = delete;
    ~ProgramAsset();

    const std::string &id() const { return id_; }
    Result<std::shared_ptr<ProgramExecutable>, std::string> resolve() const;
    Result<std::shared_ptr<ProgramExecutable>, std::string> resolve(const ProgramVariant &variant) const;

private:
    friend class ProgramGraph;
    Result<std::shared_ptr<ProgramExecutable>, std::string> resolve(const VernonProgramVariantSelector *selector) const;

    std::string id_;
    SharedProgramRuntime runtime_;
    VernonProgramBundle *bundle_{};
};

} // namespace vernon::program

#endif
