#ifndef VERNON_GEOMETRY_TESTS_FUZZ_BYTES_H
#define VERNON_GEOMETRY_TESTS_FUZZ_BYTES_H

#include "utils/option.hpp"
#include "utils/types.h"

#include <vector>

namespace vernon::geometry::fuzz_ops {

class ByteReader {
public:
    ByteReader(const u8 *data, usize size) : data_(data), size_(size) {}

    bool next(u8 &value) {
        if (size_ == 0) {
            return false;
        }
        value = *data_++;
        --size_;
        return true;
    }

private:
    const u8 *data_;
    usize size_;
};

template <typename Index> Option<Index> pick(const std::vector<Index> &live, ByteReader &reader) {
    u8 value = 0;
    if (live.empty() || !reader.next(value)) {
        return none;
    }
    return live[value % live.size()];
}

/// \brief Operations may reject their input; only the invariants checked afterwards matter.
template <typename R> void attempt(R &&) {}

} // namespace vernon::geometry::fuzz_ops

#endif
