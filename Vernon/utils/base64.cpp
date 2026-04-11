#include "base64.h"
#include <algorithm>

namespace vernon::utils {

Base64::Base64() {
    decode_map_['='] = 0;
    decode_map_['A'] = 0;
    decode_map_['B'] = 1;
    decode_map_['C'] = 2;
    decode_map_['D'] = 3;
    decode_map_['E'] = 4;
    decode_map_['F'] = 5;
    decode_map_['G'] = 6;
    decode_map_['H'] = 7;
    decode_map_['I'] = 8;
    decode_map_['J'] = 9;
    decode_map_['K'] = 10;
    decode_map_['L'] = 11;
    decode_map_['M'] = 12;
    decode_map_['N'] = 13;
    decode_map_['O'] = 14;
    decode_map_['P'] = 15;
    decode_map_['Q'] = 16;
    decode_map_['R'] = 17;
    decode_map_['S'] = 18;
    decode_map_['T'] = 19;
    decode_map_['U'] = 20;
    decode_map_['V'] = 21;
    decode_map_['W'] = 22;
    decode_map_['X'] = 23;
    decode_map_['Y'] = 24;
    decode_map_['Z'] = 25;
    decode_map_['a'] = 26;
    decode_map_['b'] = 27;
    decode_map_['c'] = 28;
    decode_map_['d'] = 29;
    decode_map_['e'] = 30;
    decode_map_['f'] = 31;
    decode_map_['g'] = 32;
    decode_map_['h'] = 33;
    decode_map_['i'] = 34;
    decode_map_['j'] = 35;
    decode_map_['k'] = 36;
    decode_map_['l'] = 37;
    decode_map_['m'] = 38;
    decode_map_['n'] = 39;
    decode_map_['o'] = 40;
    decode_map_['p'] = 41;
    decode_map_['q'] = 42;
    decode_map_['r'] = 43;
    decode_map_['s'] = 44;
    decode_map_['t'] = 45;
    decode_map_['u'] = 46;
    decode_map_['v'] = 47;
    decode_map_['w'] = 48;
    decode_map_['x'] = 49;
    decode_map_['y'] = 50;
    decode_map_['z'] = 51;
    decode_map_['0'] = 52;
    decode_map_['1'] = 53;
    decode_map_['2'] = 54;
    decode_map_['3'] = 55;
    decode_map_['4'] = 56;
    decode_map_['5'] = 57;
    decode_map_['6'] = 58;
    decode_map_['7'] = 59;
    decode_map_['8'] = 60;
    decode_map_['9'] = 61;
    decode_map_['+'] = 62;
    decode_map_['/'] = 63;
}

std::vector<u8> Base64::encode(const void *ptr, usize size) const {
    const u8 *data = reinterpret_cast<const u8 *>(ptr);
    std::vector<u8> p;
    if (size == 0) {
        return p;
    }
    i32 padding_num = static_cast<i32>((24 - (size << 3) % 24) >> 3);
    padding_num %= 3;
    // (count, value): reserve size+padding_num elements, init to 0 for padding
    std::vector<u8> padding_data(size + static_cast<usize>(padding_num), 0);
    for (usize i = 0; i < size; ++i) {
        padding_data[i] = data[i];
    }
    for (usize i = 0; i < padding_data.size(); i += 3) {
        u32 combine_value = (static_cast<u32>(padding_data[i]) << 16) | (static_cast<u32>(padding_data[i + 1]) << 8) |
                            static_cast<u32>(padding_data[i + 2]);
        u8 base64_mask = 0x3f;
        p.emplace_back(encode_map_[(combine_value >> 18) & base64_mask]);
        p.emplace_back(encode_map_[(combine_value >> 12) & base64_mask]);
        p.emplace_back(encode_map_[(combine_value >> 6) & base64_mask]);
        p.emplace_back(encode_map_[(combine_value)&base64_mask]);
    }
    for (i32 i = 0; i < padding_num; ++i) {
        p[p.size() - 1 - static_cast<usize>(i)] = '=';
    }
    return p;
}

std::vector<u8> Base64::decode(const void *ptr, usize size) const {
    const u8 *data = reinterpret_cast<const u8 *>(ptr);
    std::vector<u8> p;
    if (size == 0 || size % 4 != 0) {
        return p;
    }
    // Process only complete 4-byte groups to avoid out-of-bounds read
    for (usize i = 0; i < size; i += 4) {
        u32 combine_value =
            (static_cast<u32>(decode_map_.at(data[i])) << 18) | (static_cast<u32>(decode_map_.at(data[i + 1])) << 12) |
            (static_cast<u32>(decode_map_.at(data[i + 2])) << 6) | static_cast<u32>(decode_map_.at(data[i + 3]));
        p.emplace_back(static_cast<u8>((combine_value >> 16) & 0xff));
        p.emplace_back(static_cast<u8>((combine_value >> 8) & 0xff));
        p.emplace_back(static_cast<u8>(combine_value & 0xff));
    }
    i32 padding_num = 0;
    for (usize i = size; i > 0; --i) {
        if (data[i - 1] != '=') {
            break;
        }
        ++padding_num;
    }
    padding_num = std::min(padding_num, static_cast<i32>(p.size()));
    for (i32 i = 0; i < padding_num; ++i) {
        p.pop_back();
    }
    return p;
}

} // namespace vernon::utils
