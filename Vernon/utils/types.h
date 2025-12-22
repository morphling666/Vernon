#ifndef VERNON_TYPES_H
#define VERNON_TYPES_H

#include <cstdint>

namespace vernon {

#define TO_STRING(name) #name

/// \brief align rust-type
/// +----+------+------+
/// |1bit| 4bit | 3bit |
/// +----+------+------+
/// sign  bytes   type
enum class DataType : uint8_t {
    // unsign type
    U8 = 1 << 3 | 0,
    U16 = 2 << 3 | 1,
    U32 = 4 << 3 | 2,
    U64 = 8 << 3 | 3,
    // default use 64-bit machine
    USize = 8 << 3 | 4,
    // sign type
    I8 = 1 << 7 | 1 << 3 | 0,
    I16 = 1 << 7 | 2 << 3 | 1,
    I32 = 1 << 7 | 4 << 3 | 2,
    I64 = 1 << 7 | 8 << 3 | 3,
    // default use 64-bit machine
    ISize = 1 << 7 | 8 << 3 | 4,
    // float point
    F32 = 1 << 7 | 4 << 3 | 5,
    F64 = 1 << 7 | 8 << 3 | 6,
};

inline DataType getDataType(bool sign, int bytes, int ty) {
    return static_cast<DataType>(static_cast<int>(sign) << 7 | bytes << 3 | ty);
}

inline bool getSign(DataType dtype) { return (static_cast<uint8_t>(dtype) >> 7); }

inline int getBytes(DataType dtype) { return (static_cast<uint8_t>(dtype) >> 3) & static_cast<uint8_t>(0x0f); }

} // namespace vernon

#endif
