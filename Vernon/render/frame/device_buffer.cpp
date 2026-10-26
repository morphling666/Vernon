#include "render/frame/device_buffer.h"

#include "backends/rhi_error.h"
#include "backends/runtime.h"

#include <algorithm>

namespace vernon::render {

using backend::rhiLastError;

DeviceBuffer::~DeviceBuffer() {
    if (buffer_.index != VERNON_RHI_INVALID_HANDLE_INDEX) {
        (void)vernonRhiDeviceDestroyBuffer(device_, buffer_);
    }
}

Result<std::shared_ptr<DeviceBuffer>, std::string> DeviceBuffer::upload(const void *data, usize byte_size,
                                                                        usize alignment, u32 usage) {
    std::shared_ptr<DeviceBuffer> result(new DeviceBuffer(backend::Runtime::rhiDevice(), byte_size));
    VernonRhiBufferDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.size = byte_size;
    descriptor.alignment = alignment;
    descriptor.usage = usage | VERNON_RHI_BUFFER_TRANSFER_DESTINATION;
    descriptor.memory_class = VERNON_RHI_MEMORY_DEVICE;
    if (vernonRhiDeviceCreateBuffer(result->device_, &descriptor, &result->buffer_) != VERNON_RHI_STATUS_OK) {
        result->buffer_.index = static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX);
        return Err(rhiLastError(result->device_, "Failed to create a device buffer"));
    }
    auto written = result->write(data, byte_size);
    if (!written) {
        return Err(std::move(written).unwrap_err());
    }
    return Ok(std::move(result));
}

Result<Unit, std::string> DeviceBuffer::write(const void *data, usize byte_size) {
    if (byte_size != byte_size_) {
        return Err("A device buffer write must cover the whole buffer");
    }
    return write(0, data, byte_size);
}

Result<Unit, std::string> DeviceBuffer::write(usize byte_offset, const void *data, usize byte_size) {
    if (byte_offset > byte_size_ || byte_size > byte_size_ - byte_offset) {
        return Err("A device buffer write must lie inside the buffer");
    }
    if (vernonRhiDeviceUploadBuffer(device_, buffer_, byte_offset, data, byte_size) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device_, "Failed to write a device buffer"));
    }
    return Ok(unit);
}

program::ProgramBufferBinding table(const std::shared_ptr<DeviceBuffer> &buffer, VernonDataType dtype,
                                    std::vector<u64> shape, usize byte_offset) {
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
    program::ProgramBufferBinding binding;
    binding.buffer = buffer->handle();
    binding.dtype = dtype;
    binding.shape = std::move(shape);
    binding.byte_strides = std::move(byte_strides);
    binding.byte_offset = byte_offset;
    binding.byte_size = buffer->byteSize() - byte_offset;
    binding.retained_resource = buffer;
    return binding;
}

} // namespace vernon::render
