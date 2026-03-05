#ifndef VERNON_UTILS_BASE64_H
#define VERNON_UTILS_BASE64_H

#include "utils/types.h"
#include <array>
#include <unordered_map>
#include <vector>

namespace vernon::utils {

class Base64 {
public:
    Base64();
    std::vector<u8> encode(const void *ptr, usize size) const;
    std::vector<u8> decode(const void *ptr, usize size) const;

private:
    std::array<u8, 64> encode_map_ = {
        'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J', 'K', 'L', 'M', 'N', 'O', 'P', 'Q', 'R', 'S', 'T', 'U', 'V',
        'W', 'X', 'Y', 'Z', 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'k', 'l', 'm', 'n', 'o', 'p', 'q', 'r',
        's', 't', 'u', 'v', 'w', 'x', 'y', 'z', '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', '+', '/',
    };
    std::unordered_map<u8, u8> decode_map_;
};

} // namespace vernon::utils

#endif
