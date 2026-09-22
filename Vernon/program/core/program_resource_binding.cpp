#include "program/core/program_binding.h"

#include <utility>

namespace vernon::program {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

} // namespace

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const ProgramBufferBinding &buffer) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (buffer.buffer.index == VERNON_RHI_INVALID_HANDLE_INDEX || buffer.byte_size == 0 ||
        buffer.shape.size() != buffer.byte_strides.size()) {
        return Err("Program buffer binding has invalid storage or layout");
    }
    auto valid = validateParameter(*parameter, VERNON_PROGRAM_TENSOR, buffer.dtype, buffer.access, buffer.shape);
    if (!valid) {
        return valid;
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    record.identity = {&record, 1};
    record.shape = buffer.shape;
    record.strides = buffer.byte_strides;
    if (buffer.retained_resource) {
        record.retained_resources.push_back(buffer.retained_resource);
    }
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_TENSOR;
    record.argument.tensor.struct_size = sizeof(VernonTensorView);
    record.argument.tensor.storage = VERNON_TENSOR_RHI_RESOURCE;
    if (vernonRuntimeReferenceRhiBuffer(runtime_, buffer.buffer, buffer.byte_offset, buffer.byte_size,
                                        &record.argument.tensor.resource) != VERNON_STATUS_OK) {
        bindings_[parameter->slot].reset();
        return Err(runtimeError(runtime_, "Program buffer belongs to another device"));
    }
    record.argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(buffer.dtype);
    record.argument.tensor.access = buffer.access;
    record.argument.tensor.rank = static_cast<u32>(record.shape.size());
    record.argument.tensor.shape = record.shape.empty() ? nullptr : record.shape.data();
    record.argument.tensor.byte_strides = record.strides.empty() ? nullptr : record.strides.data();
    record.argument.tensor.byte_size = buffer.byte_size;
    ++bound_count_;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const ProgramImageBinding &image) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (parameter->kind != VERNON_PROGRAM_IMAGE || !parameter->image_constraint) {
        return Err("Program parameter is not an image: " + name);
    }
    if (image.view.index == VERNON_RHI_INVALID_HANDLE_INDEX) {
        return Err("Program image binding requires a valid image view");
    }
    if (parameter->image_constraint->dimension != image.dimension) {
        return Err("Program image dimension does not match: " + name);
    }
    auto valid = validateParameter(*parameter, VERNON_PROGRAM_IMAGE, VERNON_DATA_U8, parameter->access, {});
    if (!valid) {
        return valid;
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    record.identity = {&record, 1};
    if (image.retained_resource) {
        record.retained_resources.push_back(image.retained_resource);
    }
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_IMAGE;
    if (vernonRuntimeReferenceRhiImageView(runtime_, image.view, &record.argument.image.view) != VERNON_STATUS_OK) {
        bindings_[parameter->slot].reset();
        return Err(runtimeError(runtime_, "Program image belongs to another device"));
    }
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
        image.view.index == VERNON_RHI_INVALID_HANDLE_INDEX) {
        return Err("Program image update does not match: " + name);
    }
    VernonRuntimeProviderResourceReference reference{};
    if (vernonRuntimeReferenceRhiImageView(runtime_, image.view, &reference) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "Updated Program image belongs to another device"));
    }
    BindingRecord &record = *bindings_[parameter->slot];
    record.retained_resources.clear();
    if (image.retained_resource) {
        record.retained_resources.push_back(image.retained_resource);
    }
    record.argument.image.view = reference;
    ++record.identity.revision;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const ProgramSamplerBinding &sampler) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (sampler.sampler.index == VERNON_RHI_INVALID_HANDLE_INDEX) {
        return Err("Program sampler binding requires a valid sampler");
    }
    auto valid = validateParameter(*parameter, VERNON_PROGRAM_SAMPLER, VERNON_DATA_U8, parameter->access, {});
    if (!valid) {
        return valid;
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    record.identity = {&record, 1};
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_SAMPLER;
    if (vernonRuntimeReferenceRhiSampler(runtime_, sampler.sampler, &record.argument.resource) != VERNON_STATUS_OK) {
        bindings_[parameter->slot].reset();
        return Err(runtimeError(runtime_, "Program sampler belongs to another device"));
    }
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
    VernonRuntimeProviderResourceReference reference{};
    if (vernonRuntimeReferenceRhiSampler(runtime_, sampler.sampler, &reference) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "Updated Program sampler belongs to another device"));
    }
    BindingRecord &record = *bindings_[parameter->slot];
    record.argument.resource = reference;
    record.retained_resources.clear();
    if (sampler.retained_resource) {
        record.retained_resources.push_back(sampler.retained_resource);
    }
    ++record.identity.revision;
    return validateMutation();
}

} // namespace vernon::program
