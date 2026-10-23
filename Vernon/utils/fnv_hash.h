#ifndef VERNON_UTILS_FNV_HASH_H
#define VERNON_UTILS_FNV_HASH_H

#include "utils/types.h"

#include <array>
#include <filesystem>
#include <fstream>
#include <type_traits>

namespace vernon::utils {

/// FNV-1a 64, for identifying rebuildable content only, never for trust or security decisions.
inline constexpr u64 fnv_offset = 14695981039346656037ULL;
inline constexpr u64 fnv_prime = 1099511628211ULL;

inline void fnvBytes(u64 &hash, const void *data, usize size) {
    const auto *bytes = static_cast<const u8 *>(data);
    for (usize index = 0; index < size; ++index) {
        hash ^= bytes[index];
        hash *= fnv_prime;
    }
}

/// The value's bytes in memory order, which is little-endian on every target.
template <typename T> void fnvValue(u64 &hash, T value) {
    static_assert(std::is_trivially_copyable_v<T>);
    fnvBytes(hash, &value, sizeof(value));
}

/// Mixes the file's bytes; false when it cannot be read to its end.
inline bool fnvFile(u64 &hash, const std::filesystem::path &path) {
    std::ifstream source(path, std::ios::binary);
    if (!source) {
        return false;
    }
    std::array<char, 64 * 1024> buffer{};
    while (source) {
        source.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
        fnvBytes(hash, buffer.data(), static_cast<usize>(source.gcount()));
    }
    return source.eof();
}

} // namespace vernon::utils

#endif
