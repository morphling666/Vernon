#include "program_binding.h"

#include "render/graphics_runtime.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>
#include <utility>

namespace vernon::program {

struct ProgramBindingSet::SamplerResource {
    VernonRhiDevice device{};
    VernonRhiSampler handle{static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};

    ~SamplerResource() {
        if (handle.index != VERNON_RHI_INVALID_HANDLE_INDEX) {
            (void)vernonRhiDeviceDestroySampler(device, handle);
        }
    }
};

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

VernonTextureDimension textureDimension(render::TextureDimension dimension) {
    switch (dimension) {
    case render::TextureDimension::Texture2D:
        return VERNON_TEXTURE_2D;
    case render::TextureDimension::Texture3D:
        return VERNON_TEXTURE_3D;
    case render::TextureDimension::Cube:
        return VERNON_TEXTURE_CUBE;
    case render::TextureDimension::Count:
        break;
    }
    return VERNON_TEXTURE_2D;
}

template <i32 SamplerDim>
Result<std::shared_ptr<ProgramBindingSet::SamplerResource>, std::string>
createSampler(const render::SamplerDescriptor<SamplerDim> &sampler) {
    if (!render::validSamplerDescriptor(sampler)) {
        return Err("Program sampler descriptor is invalid");
    }
    const VernonRhiDevice device = render::GraphicsRuntime::rhiDevice();
    VernonRhiSamplerDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.min_filter = render::samplerRhiMinFilter(sampler.min_filter, sampler.mipmap_mode);
    descriptor.mag_filter = render::samplerRhiFilter(sampler.mag_filter);
    descriptor.mip_filter = render::samplerRhiMipmapMode(sampler.mipmap_mode);
    descriptor.address_u = render::samplerRhiAddressMode(sampler.address_modes[0]);
    descriptor.address_v = render::samplerRhiAddressMode(sampler.address_modes[1]);
    descriptor.address_w =
        render::samplerRhiAddressMode(SamplerDim == 3 ? sampler.address_modes[2] : render::SamplerAddressMode::Repeat);
    descriptor.max_anisotropy = sampler.max_anisotropy;
    auto result = std::make_shared<ProgramBindingSet::SamplerResource>();
    result->device = device;
    if (vernonRhiDeviceCreateSampler(device, &descriptor, &result->handle) != VERNON_RHI_STATUS_OK) {
        return Err("VernonRHI failed to create a Program sampler");
    }
    return Ok(std::move(result));
}

bool isGridParameter(const ProgramParameter &parameter) {
    return parameter.name == "__grid_x" || parameter.name == "__grid_y" || parameter.name == "__grid_z";
}

} // namespace

namespace binding_detail {

Result<Unit, std::string> validateParameterSlots(const std::vector<ProgramParameter> &parameters) {
    u32 slot_count = 0;
    for (const ProgramParameter &parameter : parameters) {
        if (parameter.slot == std::numeric_limits<u32>::max()) {
            return Err("Program reflection contains an invalid maximum parameter slot");
        }
        slot_count = std::max(slot_count, parameter.slot + 1);
    }
    std::vector<bool> occupied(slot_count);
    for (const ProgramParameter &parameter : parameters) {
        if (occupied[parameter.slot]) {
            return Err("Program reflection contains duplicate parameter slot " + std::to_string(parameter.slot));
        }
        occupied[parameter.slot] = true;
    }
    return Ok(unit);
}

} // namespace binding_detail

ProgramBindingSet::ProgramBindingSet(std::shared_ptr<ProgramExecutable> program)
    : program_(std::move(program)), runtime_state_(program_ != nullptr ? program_->runtime_ : nullptr),
      runtime_(runtime_state_ != nullptr ? runtime_state_->context() : nullptr) {
    if (program_ == nullptr || runtime_ == nullptr) {
        initialization_error_ = "Program binding set requires a resolved Program";
        return;
    }
    instance_ = vernonRuntimeProgramInstanceCreate(program_->native());
    if (instance_ == nullptr) {
        initialization_error_ = runtimeError(runtime_, "Failed to create Program instance");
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

ProgramBindingSet::~ProgramBindingSet() {
    if (instance_ != nullptr) {
        vernonRuntimeProgramInstanceDestroy(instance_);
    }
}

Result<Unit, std::string> ProgramBindingSet::validateParameter(const ProgramParameter &parameter,
                                                               VernonProgramArgumentKind kind, VernonDataType dtype,
                                                               VernonValueAccess access, const std::vector<u64> &shape,
                                                               bool allow_leading_dimension) const {
    if (parameter.kind != kind) {
        return Err("Program parameter kind does not match: " + parameter.name);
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
    record.identity = {&record, 1};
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
        record.identity = {&record, 1};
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
    ++record.identity.revision;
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

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const render::StreamBufferObject &buffer) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (runtime_state_->backend() != VERNON_RUNTIME_OPENGL && runtime_state_->backend() != VERNON_RUNTIME_OPENGL_ES) {
        return Err("Engine stream buffers are only available to OpenGL Programs");
    }
    const render::AttributeStream &stream = buffer.streamBuffer();
    if (!buffer.valid() || stream.layout.count == 0 || stream.layout.stride == 0 ||
        stream.layout.stride % sizeof(float) != 0) {
        return Err("Program stream binding requires a valid f32 AttributeStream");
    }
    std::vector<u64> shape;
    if (parameter->static_shape.empty()) {
        shape = {stream.layout.count, stream.layout.stride / sizeof(float)};
    } else {
        shape = parameter->static_shape;
        if (shape.front() != 0 && shape.front() != stream.layout.count) {
            return Err("Program stream vertex count does not match the declared leading dimension: " + name);
        }
        shape.front() = stream.layout.count;
    }
    std::vector<i64> strides(shape.size());
    strides[0] = static_cast<i64>(stream.layout.stride);
    i64 stride = sizeof(float);
    for (usize index = shape.size(); index-- > 1;) {
        strides[index] = stride;
        stride *= static_cast<i64>(shape[index]);
    }
    auto valid = validateParameter(*parameter, VERNON_PROGRAM_TENSOR, VERNON_DATA_F32, parameter->access, shape);
    if (!valid) {
        return valid;
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    record.identity = {&record, 1};
    record.shape = std::move(shape);
    record.strides = std::move(strides);
    record.stream_buffer = buffer;
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_TENSOR;
    record.argument.tensor.struct_size = sizeof(VernonTensorView);
    record.argument.tensor.storage = VERNON_TENSOR_RHI_RESOURCE;
    if (vernonRuntimeReferenceRhiBuffer(runtime_, buffer.bufferHandle(), 0, buffer.byteSize(),
                                        &record.argument.tensor.resource) != VERNON_STATUS_OK) {
        bindings_[parameter->slot].reset();
        return Err(runtimeError(runtime_, "Program stream buffer belongs to another device"));
    }
    record.argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(VERNON_DATA_F32);
    record.argument.tensor.access = parameter->access;
    record.argument.tensor.rank = static_cast<u32>(record.shape.size());
    record.argument.tensor.shape = record.shape.data();
    record.argument.tensor.byte_strides = record.strides.data();
    record.argument.tensor.byte_size = buffer.byteSize();
    ++bound_count_;
    return validateMutation();
}

template <typename TextureT>
Result<Unit, std::string> ProgramBindingSet::bindTexture(const std::string &name, const TextureT &texture) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    if (parameter->kind != VERNON_PROGRAM_IMAGE || !parameter->image_constraint) {
        return Err("Program parameter is not an image: " + name);
    }
    if (!texture.valid()) {
        return Err("Program image binding requires a valid texture");
    }
    constexpr render::TextureDimension dimension =
        std::is_same_v<TextureT, render::Texture2D>   ? render::TextureDimension::Texture2D
        : std::is_same_v<TextureT, render::Texture3D> ? render::TextureDimension::Texture3D
                                                      : render::TextureDimension::Cube;
    if (parameter->image_constraint->dimension != textureDimension(dimension)) {
        return Err("Program image dimension does not match: " + name);
    }
    auto valid = validateParameter(*parameter, VERNON_PROGRAM_IMAGE, VERNON_DATA_U8, parameter->access, {});
    if (!valid) {
        return valid;
    }
    auto view = texture.deviceViewHandle();
    if (!view) {
        return Err(std::move(view).unwrap_err());
    }
    bindings_[parameter->slot].emplace();
    BindingRecord &record = *bindings_[parameter->slot];
    record.identity = {&record, 1};
    record.texture = texture;
    record.argument.slot = parameter->slot;
    record.argument.kind = VERNON_PROGRAM_IMAGE;
    if (vernonRuntimeReferenceRhiImageView(runtime_, view.unwrap(), &record.argument.image.view) != VERNON_STATUS_OK) {
        bindings_[parameter->slot].reset();
        return Err(runtimeError(runtime_, "Program image belongs to another device"));
    }
    ++bound_count_;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const render::Texture2D &texture) {
    return bindTexture(name, texture);
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const render::Texture3D &texture) {
    return bindTexture(name, texture);
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const render::TextureCubeMap &texture) {
    return bindTexture(name, texture);
}

template <i32 SamplerDim>
Result<Unit, std::string> ProgramBindingSet::bindSampler(const std::string &name,
                                                         const render::SamplerDescriptor<SamplerDim> &sampler,
                                                         bool replace) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr) {
        return Err("Unknown Program parameter: " + name);
    }
    BindingRecord *record =
        parameter->slot < bindings_.size() && bindings_[parameter->slot] ? &*bindings_[parameter->slot] : nullptr;
    if (record == nullptr) {
        if (replace) {
            return Err("Program sampler must be bound before update: " + name);
        }
        auto valid = validateParameter(*parameter, VERNON_PROGRAM_SAMPLER, VERNON_DATA_U8, parameter->access, {});
        if (!valid) {
            return valid;
        }
    } else if (!replace || record->argument.kind != VERNON_PROGRAM_SAMPLER) {
        return Err("Program sampler parameter is already bound: " + name);
    }
    auto created = createSampler(sampler);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    VernonRuntimeProviderResourceReference reference{};
    if (vernonRuntimeReferenceRhiSampler(runtime_, created.unwrap()->handle, &reference) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "Program sampler belongs to another device"));
    }
    if (record == nullptr) {
        bindings_[parameter->slot].emplace();
        record = &*bindings_[parameter->slot];
        record->identity = {record, 1};
        record->argument.slot = parameter->slot;
        record->argument.kind = VERNON_PROGRAM_SAMPLER;
        ++bound_count_;
    } else {
        ++record->identity.revision;
    }
    record->argument.resource = reference;
    record->sampler = std::move(created).unwrap();
    record->sampler_descriptor = sampler;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const render::SamplerDescriptor2D &sampler) {
    return bindSampler(name, sampler, false);
}

Result<Unit, std::string> ProgramBindingSet::bind(const std::string &name, const render::SamplerDescriptor3D &sampler) {
    return bindSampler(name, sampler, false);
}

template <typename TextureT>
Result<Unit, std::string> ProgramBindingSet::updateTexture(const std::string &name, const TextureT &texture) {
    const ProgramParameter *parameter = program_ != nullptr ? program_->findParameter(name) : nullptr;
    if (parameter == nullptr || parameter->slot >= bindings_.size() || !bindings_[parameter->slot] ||
        bindings_[parameter->slot]->argument.kind != VERNON_PROGRAM_IMAGE) {
        return Err("Program image must be bound before update: " + name);
    }
    if (!texture.valid()) {
        return Err("Program image update requires a valid texture");
    }
    constexpr render::TextureDimension dimension =
        std::is_same_v<TextureT, render::Texture2D>   ? render::TextureDimension::Texture2D
        : std::is_same_v<TextureT, render::Texture3D> ? render::TextureDimension::Texture3D
                                                      : render::TextureDimension::Cube;
    if (!parameter->image_constraint || parameter->image_constraint->dimension != textureDimension(dimension)) {
        return Err("Program image dimension does not match: " + name);
    }
    auto view = texture.deviceViewHandle();
    if (!view) {
        return Err(std::move(view).unwrap_err());
    }
    const render::DeviceTextureViewHandle view_handle = view.unwrap();
    VernonRuntimeProviderResourceReference reference{};
    if (vernonRuntimeReferenceRhiImageView(runtime_, view_handle, &reference) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "Updated Program image belongs to another device"));
    }
    BindingRecord &record = *bindings_[parameter->slot];
    record.texture = texture;
    record.argument.image.view = reference;
    ++record.identity.revision;
    return validateMutation();
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name, const render::Texture2D &texture) {
    return updateTexture(name, texture);
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name, const render::Texture3D &texture) {
    return updateTexture(name, texture);
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name, const render::TextureCubeMap &texture) {
    return updateTexture(name, texture);
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name,
                                                    const render::SamplerDescriptor2D &sampler) {
    return bindSampler(name, sampler, true);
}

Result<Unit, std::string> ProgramBindingSet::update(const std::string &name,
                                                    const render::SamplerDescriptor3D &sampler) {
    return bindSampler(name, sampler, true);
}

Result<Unit, std::string> ProgramBindingSet::indices(const render::IndexBufferObject &buffer) {
    if (index_buffer_.valid()) {
        return Err("Program index buffer is already bound");
    }
    if (!buffer.valid() || buffer.indexBuffer().index_count == 0) {
        return Err("Program indices require a valid non-empty index buffer");
    }
    index_buffer_ = buffer;
    index_byte_size_ = buffer.byteSize();
    index_count_ = static_cast<u32>(buffer.indexBuffer().index_count);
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
        if (record.identity.owner != &record || record.identity.revision == 0) {
            return Err("Program binding identity is inconsistent");
        }
    }
    if (count != bound_count_) {
        return Err("Program bound argument count is inconsistent");
    }
    return Ok(unit);
}

ProgramInvocation::ProgramInvocation(const ProgramBindingSet &bindings) : bindings_(bindings) {
    if (bindings.index_buffer_.valid()) {
        index_.type = VERNON_INDEX_U32;
        index_.index_count = bindings.index_count_;
        index_byte_size_ = bindings.index_byte_size_;
        if (vernonRuntimeReferenceRhiBuffer(bindings.runtime_, bindings.index_buffer_.bufferHandle(), 0,
                                            bindings.index_byte_size_, &index_.resource) != VERNON_STATUS_OK) {
            index_ = {};
            index_byte_size_ = 0;
        }
    }
}

Result<Unit, std::string> ProgramInvocation::target(u32 location, const render::Texture2D &texture) {
    if (!texture.valid()) {
        return Err("Program target requires a valid Texture2D");
    }
    auto view = texture.deviceViewHandle();
    if (!view) {
        return Err(std::move(view).unwrap_err());
    }
    const render::DeviceTextureViewHandle view_handle = view.unwrap();
    VernonRuntimeProviderResourceReference reference{};
    if (vernonRuntimeReferenceRhiImageView(bindings_.runtime_, view_handle, &reference) != VERNON_STATUS_OK) {
        return Err(runtimeError(bindings_.runtime_, "Program target belongs to another device"));
    }
    TargetRecord target;
    target.texture = texture;
    target.attachment.location = location;
    target.attachment.view = reference;
    target.attachment.load_operation = VERNON_RUNTIME_PROVIDER_LOAD_PRESERVE;
    target.attachment.store_operation = VERNON_RUNTIME_PROVIDER_STORE_PRESERVE;
    target.extent = texture.descriptor().size;
    const auto existing = std::find_if(targets_.begin(), targets_.end(),
                                       [&](const TargetRecord &item) { return item.attachment.location == location; });
    if (existing == targets_.end()) {
        targets_.push_back(std::move(target));
    } else {
        *existing = std::move(target);
    }
    return Ok(unit);
}

Result<Unit, std::string> ProgramInvocation::setIndexRange(u32 count, usize byte_offset) {
    if (index_.resource.identity == 0) {
        return Err("Program binding set has no index buffer");
    }
    if (count == 0 || byte_offset % sizeof(u32) != 0 || byte_offset > index_byte_size_ ||
        static_cast<usize>(count) > (index_byte_size_ - byte_offset) / sizeof(u32)) {
        return Err("Program index range is invalid");
    }
    index_.offset = byte_offset;
    index_.index_count = count;
    return Ok(unit);
}

Result<std::vector<ProgramBindingSet::InvocationArgument>, std::string> ProgramInvocation::invocationArguments() {
    std::vector<ProgramBindingSet::InvocationArgument> arguments;
    arguments.reserve(bindings_.program_->parameters().size());
    for (const auto &binding : bindings_.bindings_) {
        if (binding) {
            arguments.push_back({binding->argument, binding->identity});
        }
    }
    for (const ProgramParameter &parameter : bindings_.program_->parameters()) {
        const bool already_bound = std::any_of(arguments.begin(), arguments.end(), [&](const auto &argument) {
            return argument.argument.slot == parameter.slot;
        });
        if (already_bound) {
            continue;
        }
        if (isGridParameter(parameter)) {
            const usize axis = parameter.name.back() == 'x' ? 0 : parameter.name.back() == 'y' ? 1 : 2;
            VernonProgramArgument argument{};
            argument.slot = parameter.slot;
            argument.kind = VERNON_PROGRAM_TENSOR;
            argument.tensor.struct_size = sizeof(VernonTensorView);
            argument.tensor.storage = VERNON_TENSOR_HOST;
            argument.tensor.host_data = &grid_[axis];
            argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(VERNON_DATA_U32);
            argument.tensor.access = VERNON_ACCESS_READ;
            argument.tensor.byte_size = sizeof(u32);
            const u64 grid_identity = (static_cast<u64>(axis) << 32) | grid_[axis];
            arguments.push_back({argument, {this, grid_identity}});
            continue;
        }
        const ProgramParameter *source_parameter = nullptr;
        const ProgramBindingSet::InvocationArgument *source_argument = nullptr;
        for (const auto &argument : arguments) {
            const auto found = std::find_if(
                bindings_.program_->parameters().begin(), bindings_.program_->parameters().end(),
                [&](const ProgramParameter &candidate) { return candidate.slot == argument.argument.slot; });
            if (found != bindings_.program_->parameters().end() && found->name == parameter.name) {
                source_parameter = &*found;
                source_argument = &argument;
                break;
            }
        }
        if (source_parameter != nullptr && source_argument != nullptr && source_parameter->kind == parameter.kind) {
            VernonProgramArgument alias = source_argument->argument;
            alias.slot = parameter.slot;
            if (alias.kind == VERNON_PROGRAM_TENSOR) {
                alias.tensor.access = parameter.access;
            }
            arguments.push_back({alias, source_argument->identity});
            continue;
        }
        return Err("Program invocation has an unbound parameter: " + parameter.name);
    }
    return Ok(std::move(arguments));
}

Result<Unit, std::string> ProgramInvocation::invoke() {
    auto valid = bindings_.validate();
    if (!valid) {
        return valid;
    }
    auto arguments_result = invocationArguments();
    if (!arguments_result) {
        return Err(std::move(arguments_result).unwrap_err());
    }
    std::vector<ProgramBindingSet::InvocationArgument> arguments = std::move(arguments_result).unwrap();
    VernonProgramInvocation *invocation = vernonRuntimeProgramInstanceBeginInvocation(bindings_.instance_);
    if (invocation == nullptr) {
        return Err(runtimeError(bindings_.runtime_, "Failed to begin Program invocation"));
    }
    VernonStatus status = VERNON_STATUS_OK;
    for (const ProgramBindingSet::InvocationArgument &invocation_argument : arguments) {
        const VernonProgramArgument &argument = invocation_argument.argument;
        const std::array<u64, 3> identity{
            argument.slot, static_cast<u64>(reinterpret_cast<std::uintptr_t>(invocation_argument.identity.owner)),
            invocation_argument.identity.revision};
        const VernonProgramBindingToken token{sizeof(VernonProgramBindingToken), identity.data(), sizeof(identity)};
        status = vernonRuntimeProgramInvocationBind(invocation, &token, &argument, nullptr, 0, 0);
        if (status != VERNON_STATUS_OK) {
            break;
        }
    }

    const usize graphics_nodes = bindings_.program_->graphicsNodeCount();
    if (status == VERNON_STATUS_OK && graphics_nodes > 1) {
        status = VERNON_STATUS_INVALID_ARGUMENT;
    }
    if (status == VERNON_STATUS_OK && graphics_nodes == 1) {
        if (targets_.empty()) {
            status = VERNON_STATUS_INVALID_ARGUMENT;
        } else {
            std::vector<VernonColorAttachment> attachments;
            attachments.reserve(targets_.size());
            for (const TargetRecord &target : targets_) {
                attachments.push_back(target.attachment);
            }
            VernonRenderPass render_pass{};
            render_pass.struct_size = sizeof(render_pass);
            render_pass.color_attachments = attachments.data();
            render_pass.color_attachment_count = attachments.size();
            render_pass.render_area[2] = targets_.front().extent[0];
            render_pass.render_area[3] = targets_.front().extent[1];
            VernonDrawCommand draw{};
            draw.struct_size = sizeof(draw);
            draw.index_binding = index_.resource.identity != 0 ? &index_ : nullptr;
            draw.vertex_count = vertex_count_;
            draw.instance_count = instance_count_;
            VernonDynamicState dynamic{};
            dynamic.struct_size = sizeof(dynamic);
            dynamic.viewport[2] = targets_.front().extent[0];
            dynamic.viewport[3] = targets_.front().extent[1];
            dynamic.scissor[2] = targets_.front().extent[0];
            dynamic.scissor[3] = targets_.front().extent[1];
            const VernonProgramGraphicsControlsView &slots = *bindings_.program_->graphicsControls();
            // Persistent Program controls may be reused across invocations. The
            // token must therefore describe the payload, not an invocation-local counter.
            std::vector<u64> render_identity{
                static_cast<u64>(targets_.size()),
                targets_.front().extent[0],
                targets_.front().extent[1],
            };
            render_identity.reserve(3 + targets_.size() * 5);
            for (const TargetRecord &target : targets_) {
                render_identity.push_back(target.attachment.location);
                render_identity.push_back(target.attachment.view.identity);
                render_identity.push_back(target.attachment.view.resource.value);
                render_identity.push_back(target.attachment.load_operation);
                render_identity.push_back(target.attachment.store_operation);
            }
            const std::array<u64, 8> draw_identity{
                draw.vertex_count,
                draw.instance_count,
                static_cast<u64>(topology_),
                index_.resource.identity,
                index_.resource.resource.value,
                index_.offset,
                index_.index_count,
                static_cast<u64>(index_.type),
            };
            const VernonProgramBindingToken render_token{sizeof(VernonProgramBindingToken), render_identity.data(),
                                                         render_identity.size() * sizeof(u64)};
            const VernonProgramBindingToken draw_token{sizeof(VernonProgramBindingToken), draw_identity.data(),
                                                       sizeof(draw_identity)};
            const VernonProgramBindingToken dynamic_token{sizeof(VernonProgramBindingToken), &dynamic, sizeof(dynamic)};
            status = vernonRuntimeProgramInvocationBindRenderPass(invocation, slots.render_pass_control, &render_token,
                                                                  &render_pass, nullptr, 0);
            if (status == VERNON_STATUS_OK) {
                status = vernonRuntimeProgramInvocationBindDrawCommand(invocation, slots.draw_command_control,
                                                                       &draw_token, &draw, nullptr);
            }
            if (status == VERNON_STATUS_OK) {
                status = vernonRuntimeProgramInvocationBindDynamicState(invocation, slots.dynamic_state_control,
                                                                        &dynamic_token, &dynamic);
            }
        }
    }
    if (status == VERNON_STATUS_OK) {
        status = vernonRuntimeProgramInvocationExecute(invocation, 0, nullptr);
    }
    if (status == VERNON_STATUS_OK) {
        status = vernonRuntimeProgramInvocationCommit(invocation, nullptr);
    } else {
        vernonRuntimeProgramInvocationRollback(invocation);
    }
    vernonRuntimeProgramInvocationDestroy(invocation);
    if (status != VERNON_STATUS_OK) {
        return Err(runtimeError(bindings_.runtime_, "Program invocation failed"));
    }
    return Ok(unit);
}

} // namespace vernon::program
