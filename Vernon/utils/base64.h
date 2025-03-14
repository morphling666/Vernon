#ifndef BASE64_H
#define BASE64_H

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {
namespace utils {

class Base64 {
public:
    Base64();
    std::unique_ptr<std::vector<uint8_t>> encode(std::vector<uint8_t> &plain_str);
    std::unique_ptr<std::vector<uint8_t>> decode(std::vector<uint8_t> &base64_str);
    std::unique_ptr<std::vector<uint8_t>> decode(std::string &base64_str);

private:
    uint8_t encode_map[64] = {
        'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J', 'K', 'L', 'M', 'N', 'O', 'P', 'Q', 'R', 'S', 'T', 'U', 'V',
        'W', 'X', 'Y', 'Z', 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'k', 'l', 'm', 'n', 'o', 'p', 'q', 'r',
        's', 't', 'u', 'v', 'w', 'x', 'y', 'z', '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', '+', '/',
    };
    std::unordered_map<uint8_t, uint8_t> decode_map;
};

} // namespace utils
} // namespace vernon

#endif
