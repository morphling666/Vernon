#ifndef VERNON_RENDER_FRAME_DEVICE_BUFFER_H
#define VERNON_RENDER_FRAME_DEVICE_BUFFER_H

#include "program/core/program_binding.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <VernonRHI.h>

#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// A device-local buffer, destroyed with its last owner. Bindings retain it, so it outlives the frames that read it.
class DeviceBuffer {
public:
    /// `usage` holds VernonRhiBufferUsageBits; the upload adds TRANSFER_DESTINATION.
    static Result<std::shared_ptr<DeviceBuffer>, std::string> upload(const void *data, usize byte_size, usize alignment,
                                                                     u32 usage = VERNON_RHI_BUFFER_STORAGE);

    DeviceBuffer(const DeviceBuffer &) = delete;
    DeviceBuffer &operator=(const DeviceBuffer &) = delete;
    ~DeviceBuffer();

    VernonRhiBuffer handle() const { return buffer_; }
    usize byteSize() const { return byte_size_; }

private:
    DeviceBuffer(VernonRhiDevice device, usize byte_size) : device_(device), byte_size_(byte_size) {}

    VernonRhiDevice device_;
    VernonRhiBuffer buffer_{static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
    usize byte_size_;
};

template <typename T>
Result<std::shared_ptr<DeviceBuffer>, std::string> upload(const std::vector<T> &values,
                                                          u32 usage = VERNON_RHI_BUFFER_STORAGE) {
    return DeviceBuffer::upload(values.data(), values.size() * sizeof(T), alignof(T), usage);
}

/// Binds `buffer` as a row-major table of 4-byte `dtype` elements: `rows` x `columns`, or `rows` when `columns` is 0.
/// The table must fit in the buffer.
program::ProgramBufferBinding table(const std::shared_ptr<DeviceBuffer> &buffer, VernonDataType dtype, u64 rows,
                                    u64 columns);

} // namespace vernon::render

#endif
