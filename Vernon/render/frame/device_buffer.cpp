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
    if (vernonRhiDeviceUploadBuffer(result->device_, result->buffer_, 0, data, byte_size) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(result->device_, "Failed to upload a device buffer"));
    }
    return Ok(std::move(result));
}

program::ProgramBufferBinding table(const std::shared_ptr<DeviceBuffer> &buffer, VernonDataType dtype, u64 rows,
                                    u64 columns) {
    constexpr i64 element_bytes = 4;
    if (dtype != VERNON_DATA_F32 && dtype != VERNON_DATA_U32 && dtype != VERNON_DATA_I32) {
        utils::raw_panic("a device buffer table holds 4-byte elements");
    }
    if (rows * std::max<u64>(columns, 1) * element_bytes > buffer->byteSize()) {
        utils::raw_panic("a device buffer table does not fit in its buffer");
    }
    program::ProgramBufferBinding binding;
    binding.buffer = buffer->handle();
    binding.dtype = dtype;
    binding.shape = columns == 0 ? std::vector<u64>{rows} : std::vector<u64>{rows, columns};
    binding.byte_strides = columns == 0 ? std::vector<i64>{element_bytes}
                                        : std::vector<i64>{static_cast<i64>(columns) * element_bytes, element_bytes};
    binding.byte_size = buffer->byteSize();
    binding.retained_resource = buffer;
    return binding;
}

} // namespace vernon::render
