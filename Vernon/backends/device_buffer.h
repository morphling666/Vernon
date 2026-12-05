#ifndef VERNON_BACKENDS_DEVICE_BUFFER_H
#define VERNON_BACKENDS_DEVICE_BUFFER_H

#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <VernonHal.h>

#include <memory>
#include <string>
#include <vector>

namespace vernon::backend {

/// The home of a buffer the host also reaches: unified memory where the device has it, which there is the device's
/// own memory at full speed, so choosing it loses nothing; device memory elsewhere.
VernonHalMemory hostReachableMemory(VernonHalDevice *device);

/// A device-local buffer, destroyed with its last owner. Bindings retain it, so it outlives the frames that read it.
/// Without a device it is the graphics device's; a Program binds only buffers of the device it runs on.
class DeviceBuffer {
public:
    /// `usage` holds VernonHalBufferUsageBits.
    static Result<std::shared_ptr<DeviceBuffer>, std::string> upload(const void *data, usize byte_size,
                                                                     u32 usage = VERNON_HAL_BUFFER_STORAGE);
    /// `memory` is the buffer's home: device memory, or unified memory the host reaches (`hostAddress`) on a device
    /// that has it.
    static Result<std::shared_ptr<DeviceBuffer>, std::string> upload(VernonHalDevice *device, const void *data,
                                                                     usize byte_size,
                                                                     u32 usage = VERNON_HAL_BUFFER_STORAGE,
                                                                     VernonHalMemory memory = VERNON_HAL_MEMORY_DEVICE);
    /// A buffer whose contents are undefined until written.
    static Result<std::shared_ptr<DeviceBuffer>, std::string> create(usize byte_size,
                                                                     u32 usage = VERNON_HAL_BUFFER_STORAGE);
    static Result<std::shared_ptr<DeviceBuffer>, std::string> create(VernonHalDevice *device, usize byte_size,
                                                                     u32 usage = VERNON_HAL_BUFFER_STORAGE,
                                                                     VernonHalMemory memory = VERNON_HAL_MEMORY_DEVICE);

    DeviceBuffer(const DeviceBuffer &) = delete;
    DeviceBuffer &operator=(const DeviceBuffer &) = delete;
    ~DeviceBuffer();

    VernonHalBuffer *handle() const { return buffer_; }
    usize byteSize() const { return byte_size_; }
    /// Bytes the host dereferences in place: a unified buffer's mapping or a CPU device buffer's address. The host
    /// touches them only once the work that uses the buffer was waited for.
    Option<void *> hostAddress() const;
    /// The address the device's kernels take (vernonHalBufferGetAddress) on a device that is not the host, such as
    /// CUDA's; none where buffers have no address.
    Option<void *> deviceAddress() const;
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
    DeviceBuffer(usize byte_size, VernonHalMemory memory) : byte_size_(byte_size), memory_(memory) {}

    VernonHalBuffer *buffer_{};
    usize byte_size_;
    VernonHalMemory memory_;
};

template <typename T>
Result<std::shared_ptr<DeviceBuffer>, std::string> upload(const std::vector<T> &values,
                                                          u32 usage = VERNON_HAL_BUFFER_STORAGE) {
    return DeviceBuffer::upload(values.data(), values.size() * sizeof(T), usage);
}

} // namespace vernon::backend

#endif
