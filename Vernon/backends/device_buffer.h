#ifndef VERNON_BACKENDS_DEVICE_BUFFER_H
#define VERNON_BACKENDS_DEVICE_BUFFER_H

#include "program/core/program_binding.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <VernonHal.h>

#include <memory>
#include <string>
#include <vector>

namespace vernon::backend {

/// A device-local buffer, destroyed with its last owner. Bindings retain it, so it outlives the frames that read it.
/// Without a device it is the graphics device's; a Program binds only buffers of the device it runs on.
class DeviceBuffer {
public:
    /// `usage` holds VernonHalBufferUsageBits.
    static Result<std::shared_ptr<DeviceBuffer>, std::string> upload(const void *data, usize byte_size,
                                                                     u32 usage = VERNON_HAL_BUFFER_STORAGE);
    static Result<std::shared_ptr<DeviceBuffer>, std::string>
    upload(VernonHalDevice *device, const void *data, usize byte_size, u32 usage = VERNON_HAL_BUFFER_STORAGE);
    /// A buffer whose contents are undefined until written.
    static Result<std::shared_ptr<DeviceBuffer>, std::string> create(usize byte_size,
                                                                     u32 usage = VERNON_HAL_BUFFER_STORAGE);
    static Result<std::shared_ptr<DeviceBuffer>, std::string> create(VernonHalDevice *device, usize byte_size,
                                                                     u32 usage = VERNON_HAL_BUFFER_STORAGE);

    DeviceBuffer(const DeviceBuffer &) = delete;
    DeviceBuffer &operator=(const DeviceBuffer &) = delete;
    ~DeviceBuffer();

    VernonHalBuffer *handle() const { return buffer_; }
    usize byteSize() const { return byte_size_; }
    /// Overwrites the whole buffer in queue order: work submitted before the write still reads the old contents.
    Result<Unit, std::string> write(const void *data, usize byte_size);
    template <typename T> Result<Unit, std::string> write(const std::vector<T> &values) {
        return write(values.data(), values.size() * sizeof(T));
    }
    /// Overwrites bytes [byte_offset, byte_offset + byte_size) in queue order.
    Result<Unit, std::string> write(usize byte_offset, const void *data, usize byte_size);
    /// Overwrites each region in queue order, in one submission.
    Result<Unit, std::string> write(const std::vector<VernonHalBufferWrite> &regions);
    /// Reads bytes [byte_offset, byte_offset + byte_size) after the work submitted before it.
    Result<Unit, std::string> read(usize byte_offset, void *data, usize byte_size) const;

private:
    explicit DeviceBuffer(usize byte_size) : byte_size_(byte_size) {}

    VernonHalBuffer *buffer_{};
    usize byte_size_;
};

template <typename T>
Result<std::shared_ptr<DeviceBuffer>, std::string> upload(const std::vector<T> &values,
                                                          u32 usage = VERNON_HAL_BUFFER_STORAGE) {
    return DeviceBuffer::upload(values.data(), values.size() * sizeof(T), usage);
}

/// Binds `buffer` from `byte_offset` on as a dense row-major tensor of 4-byte `dtype` elements. The tensor must fit
/// in the buffer.
program::ProgramBufferBinding table(const std::shared_ptr<DeviceBuffer> &buffer, VernonDataType dtype,
                                    std::vector<u64> shape, usize byte_offset = 0,
                                    VernonValueAccess access = VERNON_ACCESS_READ);

} // namespace vernon::backend

#endif
