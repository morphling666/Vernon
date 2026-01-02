#ifndef VERNON_TYPES_H
#define VERNON_TYPES_H

#include "type_trait.hpp"
#include <cstddef>
#include <cstdint>

namespace vernon {

using u8 = uint8_t;
using u16 = uint16_t;
using u32 = uint32_t;
using u64 = uint64_t;
using usize = size_t;

using i8 = int8_t;
using i16 = int16_t;
using i32 = int32_t;
using i64 = int64_t;
using isize = std::ptrdiff_t;

using f32 = float;
using f64 = double;

// Helper template to check if T is builtin type
template <typename T>
using is_builtin_type = is_any_same<T, u8, u16, u32, u64, usize, i8, i16, i32, i64, isize, f32, f64>;

// Helper function to simplify usage
template <typename T> constexpr bool is_builtin_type_v = is_builtin_type<T>::value;

/// \brief align rust-type
/// +----+------+------+
/// |1bit| 4bit | 3bit |
/// +----+------+------+
/// sign  bytes   type
enum class DataType : u8 {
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

inline bool getSign(DataType dtype) { return (static_cast<u8>(dtype) >> 7); }

inline i32 getBytes(DataType dtype) { return (static_cast<u8>(dtype) >> 3) & static_cast<u8>(0x0f); }

} // namespace vernon

#endif
