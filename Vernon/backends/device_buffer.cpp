#include "backends/device_buffer.h"

#include "backends/hal_error.h"
#include "backends/runtime.h"

#include <algorithm>

namespace vernon::backend {

DeviceBuffer::~DeviceBuffer() { vernonHalDestroyBuffer(buffer_); }

Result<std::shared_ptr<DeviceBuffer>, std::string> DeviceBuffer::upload(const void *data, usize byte_size, u32 usage) {
    return upload(Runtime::halDevice(), data, byte_size, usage);
}

Result<std::shared_ptr<DeviceBuffer>, std::string>
DeviceBuffer::upload(VernonHalDevice *device, const void *data, usize byte_size, u32 usage, VernonHalMemory memory) {
    auto result = create(device, byte_size, usage, memory);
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
                                                                        u32 usage, VernonHalMemory memory) {
    std::shared_ptr<DeviceBuffer> result(new DeviceBuffer(byte_size, memory));
    VernonHalBufferDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.size = byte_size;
    descriptor.usage = usage;
    descriptor.memory = memory;
    if (vernonHalCreateBuffer(device, &descriptor, &result->buffer_) != VERNON_HAL_OK) {
        result->buffer_ = nullptr;
        return Err(halLastError("Failed to create a device buffer"));
    }
    return Ok(std::move(result));
}

VernonHalMemory hostReachableMemory(VernonHalDevice *device) {
    return (vernonHalDeviceGetMemories(device) & (1u << VERNON_HAL_MEMORY_UNIFIED)) != 0 ? VERNON_HAL_MEMORY_UNIFIED
                                                                                         : VERNON_HAL_MEMORY_DEVICE;
}

namespace {

bool onHost(VernonHalBuffer *buffer) {
    return vernonHalDeviceGetBackend(vernonHalBufferGetDevice(buffer)) == VERNON_RUNTIME_CPU;
}

Option<void *> address(VernonHalBuffer *buffer) {
    void *data = nullptr;
    if (vernonHalBufferGetAddress(buffer, &data) != VERNON_HAL_OK || data == nullptr) {
        return none;
    }
    return data;
}

} // namespace

Option<void *> DeviceBuffer::hostAddress() const {
    if (memory_ == VERNON_HAL_MEMORY_UNIFIED) {
        void *data = nullptr;
        if (vernonHalBufferMap(buffer_, &data) != VERNON_HAL_OK || data == nullptr) {
            return none;
        }
        return data;
    }
    return onHost(buffer_) ? address(buffer_) : none;
}

Option<void *> DeviceBuffer::deviceAddress() const { return onHost(buffer_) ? none : address(buffer_); }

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

} // namespace vernon::backend
