#include "program/core/program_binding.h"

#include "utils/panic.hpp"

#include <utility>

namespace vernon::program {

ProgramBufferBinding table(const std::shared_ptr<backend::DeviceBuffer> &buffer, VernonDataType dtype,
                           std::vector<u64> shape, usize byte_offset, VernonValueAccess access) {
    constexpr i64 element_bytes = 4;
    if (dtype != VERNON_DATA_F32 && dtype != VERNON_DATA_U32 && dtype != VERNON_DATA_I32) {
        utils::raw_panic("a device buffer table holds 4-byte elements");
    }
    std::vector<i64> byte_strides(shape.size());
    i64 stride = element_bytes;
    for (usize axis = shape.size(); axis-- > 0;) {
        byte_strides[axis] = stride;
        stride *= static_cast<i64>(shape[axis]);
    }
    if (byte_offset > buffer->byteSize() || static_cast<u64>(stride) > buffer->byteSize() - byte_offset) {
        utils::raw_panic("a device buffer table does not fit in its buffer");
    }
    ProgramBufferBinding binding;
    binding.buffer = buffer->handle();
    binding.dtype = dtype;
    binding.access = access;
    binding.shape = std::move(shape);
    binding.byte_strides = std::move(byte_strides);
    binding.byte_offset = byte_offset;
    binding.byte_size = buffer->byteSize() - byte_offset;
    binding.retained_resource = buffer;
    return binding;
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const ProgramBufferBinding &buffer) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (buffer.buffer == nullptr || buffer.byte_size == 0 || buffer.shape.size() != buffer.byte_strides.size()) {
        return Err("Program buffer binding has invalid storage or layout");
    }
    auto valid = validateParameter(*parameter, VERNON_PROGRAM_TENSOR, buffer.dtype, buffer.access, buffer.shape);
    if (!valid) {
        return valid;
    }
    auto reference = binding_detail::referenceBuffer(runtime_, buffer.buffer, buffer.byte_offset, buffer.byte_size);
    if (!reference) {
        return Err(std::move(reference).unwrap_err());
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    record.shape = buffer.shape;
    record.strides = buffer.byte_strides;
    if (buffer.retained_resource) {
        record.retained_resources.push_back(buffer.retained_resource);
    }
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_TENSOR;
    record.argument.tensor.struct_size = sizeof(VernonTensorView);
    record.argument.tensor.storage = VERNON_TENSOR_DEVICE_RESOURCE;
    record.argument.tensor.resource = reference.unwrap();
    record.argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(buffer.dtype);
    record.argument.tensor.access = buffer.access;
    record.argument.tensor.rank = static_cast<u32>(record.shape.size());
    record.argument.tensor.shape = record.shape.empty() ? nullptr : record.shape.data();
    record.argument.tensor.byte_strides = record.strides.empty() ? nullptr : record.strides.data();
    record.argument.tensor.byte_size = buffer.byte_size;
    ++bound_count_;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name, const ProgramBufferBinding &buffer) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr || parameter->slot >= bindings_.size() || !bindings_[parameter->slot] ||
        bindings_[parameter->slot]->argument.kind != VERNON_PROGRAM_TENSOR ||
        bindings_[parameter->slot]->argument.tensor.storage != VERNON_TENSOR_DEVICE_RESOURCE) {
        return Err("Program buffer must be bound before update: " + name);
    }
    // Moving the record keeps its shape and stride storage, which its argument points into.
    std::optional<BindingRecord> previous = std::move(bindings_[parameter->slot]);
    bindings_[parameter->slot].reset();
    --bound_count_;
    auto result = bind(name, buffer);
    if (!result && !bindings_[parameter->slot]) {
        bindings_[parameter->slot] = std::move(previous);
        ++bound_count_;
    }
    return result;
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const ProgramImageBinding &image) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (parameter->kind != VERNON_PROGRAM_IMAGE || !parameter->image_constraint) {
        return Err("Program parameter is not an image: " + name);
    }
    if (image.view == nullptr) {
        return Err("Program image binding requires a valid image view");
    }
    if (parameter->image_constraint->dimension != image.dimension) {
        return Err("Program image dimension does not match: " + name);
    }
    auto valid = validateParameter(*parameter, VERNON_PROGRAM_IMAGE, VERNON_DATA_U8, parameter->access, {});
    if (!valid) {
        return valid;
    }
    auto reference = binding_detail::referenceImageView(runtime_, image.view);
    if (!reference) {
        return Err(std::move(reference).unwrap_err());
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    if (image.retained_resource) {
        record.retained_resources.push_back(image.retained_resource);
    }
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_IMAGE;
    record.argument.image.view = reference.unwrap();
    ++bound_count_;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name, const ProgramImageBinding &image) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr || parameter->slot >= bindings_.size() || !bindings_[parameter->slot] ||
        bindings_[parameter->slot]->argument.kind != VERNON_PROGRAM_IMAGE) {
        return Err("Program image must be bound before update: " + name);
    }
    if (!parameter->image_constraint || parameter->image_constraint->dimension != image.dimension ||
        image.view == nullptr) {
        return Err("Program image update does not match: " + name);
    }
    auto reference = binding_detail::referenceImageView(runtime_, image.view);
    if (!reference) {
        return Err(std::move(reference).unwrap_err());
    }
    BindingRecord &record = *bindings_[parameter->slot];
    record.retained_resources.clear();
    if (image.retained_resource) {
        record.retained_resources.push_back(image.retained_resource);
    }
    record.argument.image.view = reference.unwrap();
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const ProgramSamplerBinding &sampler) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (sampler.sampler == nullptr) {
        return Err("Program sampler binding requires a valid sampler");
    }
    auto valid = validateParameter(*parameter, VERNON_PROGRAM_SAMPLER, VERNON_DATA_U8, parameter->access, {});
    if (!valid) {
        return valid;
    }
    auto reference = binding_detail::referenceSampler(runtime_, sampler.sampler);
    if (!reference) {
        return Err(std::move(reference).unwrap_err());
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_SAMPLER;
    record.argument.resource = reference.unwrap();
    if (sampler.retained_resource) {
        record.retained_resources.push_back(sampler.retained_resource);
    }
    ++bound_count_;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name, const ProgramSamplerBinding &sampler) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr || parameter->slot >= bindings_.size() || !bindings_[parameter->slot] ||
        bindings_[parameter->slot]->argument.kind != VERNON_PROGRAM_SAMPLER) {
        return Err("Program sampler must be bound before update: " + name);
    }
    auto reference = binding_detail::referenceSampler(runtime_, sampler.sampler);
    if (!reference) {
        return Err(std::move(reference).unwrap_err());
    }
    BindingRecord &record = *bindings_[parameter->slot];
    record.argument.resource = reference.unwrap();
    record.retained_resources.clear();
    if (sampler.retained_resource) {
        record.retained_resources.push_back(sampler.retained_resource);
    }
    return validateMutation();
}

} // namespace vernon::program
