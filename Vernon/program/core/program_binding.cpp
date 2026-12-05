#include "program/core/program_binding.h"

#include "backends/hal_error.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <utility>

namespace vernon::program {

namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

bool shapeMatches(const std::vector<u64> &expected, const std::vector<u64> &actual, bool allow_leading_dimension) {
    if (expected.empty()) {
        return true;
    }
    const usize offset = allow_leading_dimension && actual.size() == expected.size() + 1 ? 1 : 0;
    if (actual.size() != expected.size() + offset) {
        return false;
    }
    for (usize index = 0; index < expected.size(); ++index) {
        if (expected[index] != 0 && expected[index] != actual[index + offset]) {
            return false;
        }
    }
    return true;
}

usize dataTypeSize(VernonDataType dtype) {
    switch (dtype) {
    case VERNON_DATA_BOOL:
    case VERNON_DATA_U8:
        return 1;
    case VERNON_DATA_F16:
        return 2;
    case VERNON_DATA_I32:
    case VERNON_DATA_U32:
    case VERNON_DATA_F32:
        return 4;
    case VERNON_DATA_F64:
        return 8;
    }
    return 0;
}

Result<usize, std::string> packedByteSize(VernonDataType dtype, const std::vector<u64> &shape) {
    usize bytes = dataTypeSize(dtype);
    if (bytes == 0) {
        return Err("Program Tensor has an unsupported data type");
    }
    for (u64 extent : shape) {
        if (extent == 0 || extent > std::numeric_limits<usize>::max() / bytes) {
            return Err("Program Tensor shape is invalid");
        }
        bytes *= static_cast<usize>(extent);
    }
    return Ok(bytes);
}

bool isGridParameter(const ProgramParameter &parameter) {
    return parameter.name == "__grid_x" || parameter.name == "__grid_y" || parameter.name == "__grid_z";
}

} // namespace

ProgramBindingSet::ProgramBindingSet(std::shared_ptr<ProgramExecutable> program)
    : program_(std::move(program)), runtime_state_(program_ != nullptr ? program_->runtime_ : nullptr),
      runtime_(runtime_state_ != nullptr ? runtime_state_->context() : nullptr) {
    if (program_ == nullptr || runtime_ == nullptr) {
        initialization_error_ = "Program binding set requires a resolved Program";
        return;
    }
    u32 slot_count = 0;
    for (const ProgramParameter &parameter : program_->parameters()) {
        if (parameter.slot != std::numeric_limits<u32>::max()) {
            slot_count = std::max(slot_count, parameter.slot + 1);
        }
    }
    parameters_by_slot_.resize(slot_count);
    bindings_.resize(slot_count);
    for (const ProgramParameter &parameter : program_->parameters()) {
        if (parameter.slot < parameters_by_slot_.size()) {
            parameters_by_slot_[parameter.slot] = &parameter;
        }
    }
}

ProgramBindingSet::~ProgramBindingSet() = default;

Result<Unit, std::string> ProgramBindingSet::validateParameter(const ProgramParameter &parameter,
                                                               VernonProgramArgumentKind kind, VernonDataType dtype,
                                                               VernonValueAccess access, const std::vector<u64> &shape,
                                                               bool allow_leading_dimension) const {
    if (parameter.kind != kind) {
        return Err("Program parameter kind does not match: " + parameter.name);
    }
    if (kind == VERNON_PROGRAM_TENSOR && parameter.value_layout.structured()) {
        return Err("Program parameter is a structured Value; bind its packed bytes with bindValue: " + parameter.name);
    }
    if (kind == VERNON_PROGRAM_TENSOR && parameter.dtype != dtype) {
        return Err("Program parameter data type does not match: " + parameter.name);
    }
    if (kind == VERNON_PROGRAM_TENSOR && parameter.access != access) {
        return Err("Program parameter access does not match: " + parameter.name);
    }
    if (!shapeMatches(parameter.static_shape, shape, allow_leading_dimension)) {
        return Err("Program parameter shape does not match: " + parameter.name);
    }
    if (parameter.slot >= bindings_.size() || parameters_by_slot_[parameter.slot] != &parameter) {
        return Err("Program parameter slot metadata is inconsistent: " + parameter.name);
    }
    if (bindings_[parameter.slot]) {
        return Err("Program parameter is already bound: " + parameter.name);
    }
    return Ok(unit);
}

Result<Unit, std::string> ProgramBindingSet::bindTensor(const ProgramParameter &parameter,
                                                        const ProgramTensorView &tensor, bool allow_leading_dimension) {
    if (tensor.host_data_ == nullptr || tensor.shape_.size() != tensor.byte_strides_.size() || tensor.byte_size_ == 0) {
        return Err("Program Tensor view has invalid storage or layout");
    }
    auto valid = validateParameter(parameter, VERNON_PROGRAM_TENSOR, tensor.dtype_, tensor.access_, tensor.shape_,
                                   allow_leading_dimension);
    if (!valid) {
        return valid;
    }
    bindings_[parameter.slot].emplace();
    BindingRecord &record = *bindings_[parameter.slot];
    record.shape = tensor.shape_;
    record.strides = tensor.byte_strides_;
    record.external_host_data = tensor.host_data_;
    record.argument.slot = parameter.slot;
    record.argument.kind = VERNON_PROGRAM_TENSOR;
    record.argument.tensor.struct_size = sizeof(VernonTensorView);
    record.argument.tensor.storage = VERNON_TENSOR_HOST;
    record.argument.tensor.host_data = tensor.host_data_;
    record.argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(tensor.dtype_);
    record.argument.tensor.access = tensor.access_;
    record.argument.tensor.rank = static_cast<u32>(record.shape.size());
    record.argument.tensor.shape = record.shape.empty() ? nullptr : record.shape.data();
    record.argument.tensor.byte_strides = record.strides.empty() ? nullptr : record.strides.data();
    record.argument.tensor.byte_offset = tensor.byte_offset_;
    record.argument.tensor.byte_size = tensor.byte_size_;
    ++bound_count_;
    return Ok(unit);
}

Result<Unit, std::string> ProgramBindingSet::bindOwnedValue(const std::string &name, const void *data,
                                                            VernonDataType dtype, std::vector<u64> shape,
                                                            std::vector<i64> byte_strides, usize byte_size,
                                                            bool update_value) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (data == nullptr || byte_size == 0 || shape.size() != byte_strides.size()) {
        return Err("Owned Program value has invalid storage or layout");
    }
    if (!update_value) {
        auto valid = validateParameter(*parameter, VERNON_PROGRAM_TENSOR, dtype, VERNON_ACCESS_READ, shape);
        if (!valid) {
            return valid;
        }
        bindings_[parameter->slot].emplace();
        BindingRecord &record = *bindings_[parameter->slot];
        record.shape = std::move(shape);
        record.strides = std::move(byte_strides);
        record.host_value.resize((byte_size + sizeof(std::max_align_t) - 1) / sizeof(std::max_align_t));
        std::memcpy(record.host_value.data(), data, byte_size);
        record.argument.slot = parameter->slot;
        record.argument.kind = VERNON_PROGRAM_TENSOR;
        record.argument.tensor.struct_size = sizeof(VernonTensorView);
        record.argument.tensor.storage = VERNON_TENSOR_HOST;
        record.argument.tensor.host_data = record.host_value.data();
        record.argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(dtype);
        record.argument.tensor.access = VERNON_ACCESS_READ;
        record.argument.tensor.rank = static_cast<u32>(record.shape.size());
        record.argument.tensor.shape = record.shape.empty() ? nullptr : record.shape.data();
        record.argument.tensor.byte_strides = record.strides.empty() ? nullptr : record.strides.data();
        record.argument.tensor.byte_size = byte_size;
        ++bound_count_;
        return validateMutation();
    }
    if (parameter->slot >= bindings_.size() || !bindings_[parameter->slot]) {
        return Err("Program parameter must be bound before update: " + name);
    }
    BindingRecord &record = *bindings_[parameter->slot];
    VernonProgramArgument &argument = record.argument;
    if (record.host_value.empty() || argument.kind != VERNON_PROGRAM_TENSOR ||
        argument.tensor.element_layout.byte_size != vernonRuntimeGetScalarValueLayout(dtype).byte_size ||
        argument.tensor.rank != shape.size() || argument.tensor.byte_size != byte_size) {
        return Err("Program parameter cannot be updated with the supplied value: " + name);
    }
    for (usize dimension = 0; dimension < shape.size(); ++dimension) {
        if (argument.tensor.shape[dimension] != shape[dimension] ||
            argument.tensor.byte_strides[dimension] != byte_strides[dimension]) {
            return Err("Program parameter update layout does not match: " + name);
        }
    }
    std::memcpy(record.host_value.data(), data, byte_size);
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::bindValue(const std::string &name, const void *data, usize byte_size) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (parameter->kind != VERNON_PROGRAM_TENSOR || !parameter->static_shape.empty() ||
        parameter->access != VERNON_ACCESS_READ) {
        return Err("Program parameter is not a read-only Value: " + name);
    }
    if (data == nullptr || byte_size == 0 || byte_size != parameter->value_layout.byte_size ||
        parameter->element_layout.byte_size != byte_size) {
        return Err("Program Value size does not match its reflected layout: " + name);
    }
    if (parameter->slot >= bindings_.size() || parameters_by_slot_[parameter->slot] != parameter) {
        return Err("Program parameter slot metadata is inconsistent: " + name);
    }
    if (bindings_[parameter->slot]) {
        return Err("Program parameter is already bound: " + name);
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    record.host_value.resize((byte_size + sizeof(std::max_align_t) - 1) / sizeof(std::max_align_t));
    std::memcpy(record.host_value.data(), data, byte_size);
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_TENSOR;
    record.argument.tensor.struct_size = sizeof(VernonTensorView);
    record.argument.tensor.storage = VERNON_TENSOR_HOST;
    record.argument.tensor.host_data = record.host_value.data();
    record.argument.tensor.element_layout = parameter->element_layout;
    record.argument.tensor.access = VERNON_ACCESS_READ;
    record.argument.tensor.byte_size = byte_size;
    record.reflected_value_layout = true;
    ++bound_count_;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::updateValue(const std::string &name, const void *data, usize byte_size) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (parameter->slot >= bindings_.size() || !bindings_[parameter->slot]) {
        return Err("Program parameter must be bound before update: " + name);
    }
    BindingRecord &record = *bindings_[parameter->slot];
    if (data == nullptr || !record.reflected_value_layout || record.argument.tensor.byte_size != byte_size) {
        return Err("Program parameter cannot be updated with the supplied Value: " + name);
    }
    std::memcpy(record.host_value.data(), data, byte_size);
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const ProgramTensor &tensor) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (tensor.runtime_ != runtime_state_) {
        return Err("Program Tensor belongs to a different runtime context");
    }
    auto result = bindTensor(*parameter, tensor.view());
    if (result) {
        bindings_[parameter->slot]->retained_tensor = tensor.storage_;
    }
    return result ? validateMutation() : result;
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const ProgramTensorView &tensor) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    auto result = bindTensor(*parameter, tensor);
    return result ? validateMutation() : result;
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name, const ProgramTensorView &tensor) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (parameter->slot >= bindings_.size() || !bindings_[parameter->slot] ||
        bindings_[parameter->slot]->external_host_data == nullptr) {
        return Err("Program parameter must be bound to a Tensor view before update: " + name);
    }
    // Moving the record keeps its shape and stride storage, which its argument points into.
    std::optional<BindingRecord> previous = std::move(bindings_[parameter->slot]);
    bindings_[parameter->slot].reset();
    --bound_count_;
    auto result = bindTensor(*parameter, tensor);
    if (!result) {
        bindings_[parameter->slot] = std::move(previous);
        ++bound_count_;
        return result;
    }
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::validateMutation() const {
#ifndef NDEBUG
    return validate();
#else
    return Ok(unit);
#endif
}

Result<Unit, std::string> ProgramBindingSet::validate() const {
    if (!initialization_error_.empty()) {
        return Err(initialization_error_);
    }
    auto slots = binding_detail::validateParameterSlots(program_->parameters());
    if (!slots) {
        return slots;
    }
    if (parameters_by_slot_.size() != bindings_.size()) {
        return Err("Program binding slot tables have different sizes");
    }
    usize count = 0;
    for (usize slot = 0; slot < bindings_.size(); ++slot) {
        if (!bindings_[slot]) {
            continue;
        }
        ++count;
        const BindingRecord &record = *bindings_[slot];
        if (record.argument.slot != slot || parameters_by_slot_[slot] == nullptr ||
            record.argument.kind != parameters_by_slot_[slot]->kind) {
            return Err("Program binding does not match its reflected slot");
        }
    }
    if (count != bound_count_) {
        return Err("Program bound argument count is inconsistent");
    }
    return Ok(unit);
}

namespace binding_detail {

namespace {

Result<VernonRuntimeProviderResourceReference, std::string>
reference(VernonRuntimeContext *runtime, VernonHalDevice *device, const char *what,
          const std::function<VernonHalStatus(VernonRuntimeProviderResourceReference *)> &make) {
    if (device == nullptr || vernonHalDeviceGetRuntime(device) != runtime) {
        return Err(std::string(what) + " belongs to another device");
    }
    VernonRuntimeProviderResourceReference output{};
    if (make(&output) != VERNON_HAL_OK) {
        return Err(backend::halLastError(std::string("Failed to reference a ") + what));
    }
    return Ok(output);
}

} // namespace

Result<VernonRuntimeProviderResourceReference, std::string>
referenceBuffer(VernonRuntimeContext *runtime, const VernonHalBuffer *buffer, u64 offset, u64 size) {
    return reference(runtime, vernonHalBufferGetDevice(buffer), "Program buffer",
                     [&](auto *output) { return vernonHalReferenceBuffer(buffer, offset, size, output); });
}

Result<VernonRuntimeProviderResourceReference, std::string> referenceImageView(VernonRuntimeContext *runtime,
                                                                               const VernonHalImageView *view) {
    return reference(runtime, vernonHalImageGetDevice(vernonHalImageViewGetImage(view)), "Program image view",
                     [&](auto *output) { return vernonHalReferenceImageView(view, output); });
}

Result<VernonRuntimeProviderResourceReference, std::string> referenceSampler(VernonRuntimeContext *runtime,
                                                                             const VernonHalSampler *sampler) {
    return reference(runtime, vernonHalSamplerGetDevice(sampler), "Program sampler",
                     [&](auto *output) { return vernonHalReferenceSampler(sampler, output); });
}

} // namespace binding_detail

} // namespace vernon::program
