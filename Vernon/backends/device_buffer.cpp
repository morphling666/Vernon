#include "backends/device_buffer.h"

#include "backends/hal_error.h"
#include "backends/runtime.h"

#include <algorithm>

namespace vernon::backend {

DeviceBuffer::~DeviceBuffer() { vernonHalDestroyBuffer(buffer_); }

Result<std::shared_ptr<DeviceBuffer>, std::string> DeviceBuffer::upload(const void *data, usize byte_size, u32 usage) {
    return upload(Runtime::halDevice(), data, byte_size, usage);
}

Result<std::shared_ptr<DeviceBuffer>, std::string> DeviceBuffer::upload(VernonHalDevice *device, const void *data,
                                                                        usize byte_size, u32 usage) {
    auto result = create(device, byte_size, usage);
    if (!result) {
        return result;
    }
    auto written = result.unwrap()->write(data, byte_size);
    if (!written) {
        return Err(std::move(written).unwrap_err());
    }
    return result;
}

Result<std::shared_ptr<DeviceBuffer>, std::string> DeviceBuffer::create(usize byte_size, u32 usage) {
    return create(Runtime::halDevice(), byte_size, usage);
}

Result<std::shared_ptr<DeviceBuffer>, std::string> DeviceBuffer::create(VernonHalDevice *device, usize byte_size,
                                                                        u32 usage) {
    std::shared_ptr<DeviceBuffer> result(new DeviceBuffer(byte_size));
    VernonHalBufferDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.size = byte_size;
    descriptor.usage = usage;
    descriptor.memory = VERNON_HAL_MEMORY_DEVICE;
    if (vernonHalCreateBuffer(device, &descriptor, &result->buffer_) != VERNON_HAL_OK) {
        result->buffer_ = nullptr;
        return Err(halLastError("Failed to create a device buffer"));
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
    const VernonHalBufferWrite region{byte_offset, data, byte_size};
    if (vernonHalBufferWrite(buffer_, &region, 1) != VERNON_HAL_OK) {
        return Err(halLastError("Failed to write a device buffer"));
    }
    return Ok(unit);
}

Result<Unit, std::string> DeviceBuffer::write(const std::vector<VernonHalBufferWrite> &regions) {
    for (const VernonHalBufferWrite &region : regions) {
        if (region.offset > byte_size_ || region.size > byte_size_ - region.offset) {
            return Err("A device buffer write must lie inside the buffer");
        }
    }
    if (!regions.empty() && vernonHalBufferWrite(buffer_, regions.data(), regions.size()) != VERNON_HAL_OK) {
        return Err(halLastError("Failed to write a device buffer"));
    }
    return Ok(unit);
}

Result<Unit, std::string> DeviceBuffer::read(usize byte_offset, void *data, usize byte_size) const {
    if (byte_offset > byte_size_ || byte_size > byte_size_ - byte_offset) {
        return Err("A device buffer read must lie inside the buffer");
    }
    const VernonHalBufferRead region{byte_offset, data, byte_size};
    if (vernonHalBufferRead(buffer_, &region, 1) != VERNON_HAL_OK) {
        return Err(halLastError("Failed to read a device buffer"));
    }
    return Ok(unit);
}

program::ProgramBufferBinding table(const std::shared_ptr<DeviceBuffer> &buffer, VernonDataType dtype,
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
    program::ProgramBufferBinding binding;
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

} // namespace vernon::backend
