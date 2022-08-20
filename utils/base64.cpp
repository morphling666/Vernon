#include "base64.h"
#include <iostream>
using namespace std;

namespace Vernon {

Base64::Base64() {
    decode_map['='] = 0;
    decode_map['A'] = 0;
    decode_map['B'] = 1;
    decode_map['C'] = 2;
    decode_map['D'] = 3;
    decode_map['E'] = 4;
    decode_map['F'] = 5;
    decode_map['G'] = 6;
    decode_map['H'] = 7;
    decode_map['I'] = 8;
    decode_map['J'] = 9;
    decode_map['K'] = 10;
    decode_map['L'] = 11;
    decode_map['M'] = 12;
    decode_map['N'] = 13;
    decode_map['O'] = 14;
    decode_map['P'] = 15;
    decode_map['Q'] = 16;
    decode_map['R'] = 17;
    decode_map['S'] = 18;
    decode_map['T'] = 19;
    decode_map['U'] = 20;
    decode_map['V'] = 21;
    decode_map['W'] = 22;
    decode_map['X'] = 23;
    decode_map['Y'] = 24;
    decode_map['Z'] = 25;
    decode_map['a'] = 26;
    decode_map['b'] = 27;
    decode_map['c'] = 28;
    decode_map['d'] = 29;
    decode_map['e'] = 30;
    decode_map['f'] = 31;
    decode_map['g'] = 32;
    decode_map['h'] = 33;
    decode_map['i'] = 34;
    decode_map['j'] = 35;
    decode_map['k'] = 36;
    decode_map['l'] = 37;
    decode_map['m'] = 38;
    decode_map['n'] = 39;
    decode_map['o'] = 40;
    decode_map['p'] = 41;
    decode_map['q'] = 42;
    decode_map['r'] = 43;
    decode_map['s'] = 44;
    decode_map['t'] = 45;
    decode_map['u'] = 46;
    decode_map['v'] = 47;
    decode_map['w'] = 48;
    decode_map['x'] = 49;
    decode_map['y'] = 50;
    decode_map['z'] = 51;
    decode_map['0'] = 52;
    decode_map['1'] = 53;
    decode_map['2'] = 54;
    decode_map['3'] = 55;
    decode_map['4'] = 56;
    decode_map['5'] = 57;
    decode_map['6'] = 58;
    decode_map['7'] = 59;
    decode_map['8'] = 60;
    decode_map['9'] = 61;
    decode_map['+'] = 62;
    decode_map['/'] = 63;
}

unique_ptr<vector<uint8_t>> Base64::encode(vector<uint8_t> &plain_str) {
    unique_ptr<vector<uint8_t>> p(new vector<uint8_t>());
    int padding_num = (24 - (plain_str.size() << 3) % 24) >> 3;
    padding_num %= 3;
    for (int i = 0; i < padding_num; ++i)
        plain_str.emplace_back(0);
    for (size_t i = 0; i < plain_str.size(); i += 3) {
        uint32_t combine_value =
            (plain_str[i] << 16) | (plain_str[i + 1] << 8) | plain_str[i + 2];
        uint8_t base64_mask = 0x3f;
        p->emplace_back(encode_map[(combine_value >> 18) & base64_mask]);
        p->emplace_back(encode_map[(combine_value >> 12) & base64_mask]);
        p->emplace_back(encode_map[(combine_value >> 6) & base64_mask]);
        p->emplace_back(encode_map[(combine_value)&base64_mask]);
    }
    for (int i = 0; i < padding_num; ++i)
        p->at(p->size() - 1 - i) = '=';
    return p;
}

unique_ptr<vector<uint8_t>> Base64::decode(vector<uint8_t> &base64_str) {
    unique_ptr<vector<uint8_t>> p(new vector<uint8_t>());
    int padding_num = 0;
    for (size_t i = 0; i < base64_str.size(); i += 4) {
        uint32_t combine_value = (decode_map[base64_str[i]] << 18) |
                                 (decode_map[base64_str[i + 1]] << 12) |
                                 (decode_map[base64_str[i + 2]] << 6) |
                                 decode_map[base64_str[i + 3]];
        uint8_t ascii_mask = 0xff;
        p->emplace_back((combine_value >> 16) & ascii_mask);
        p->emplace_back((combine_value >> 8) & ascii_mask);
        p->emplace_back((combine_value)&ascii_mask);
    }
    for (size_t i = base64_str.size() - 1; i >= 0; --i) {
        if (base64_str[i] != '=')
            break;
        else
            ++padding_num;
    }
    for (int i = 0; i < padding_num; ++i)
        p->pop_back();
    return p;
}

unique_ptr<vector<uint8_t>> Base64::decode(string &base64_str) {
    unique_ptr<vector<uint8_t>> p(new vector<uint8_t>());
    int padding_num = 0;
    for (size_t i = 0; i < base64_str.size(); i += 4) {
        uint32_t combine_value = (decode_map[base64_str[i]] << 18) |
                                 (decode_map[base64_str[i + 1]] << 12) |
                                 (decode_map[base64_str[i + 2]] << 6) |
                                 decode_map[base64_str[i + 3]];
        uint8_t ascii_mask = 0xff;
        p->emplace_back((combine_value >> 16) & ascii_mask);
        p->emplace_back((combine_value >> 8) & ascii_mask);
        p->emplace_back((combine_value)&ascii_mask);
    }
    for (size_t i = base64_str.size() - 1; i >= 0; --i) {
        if (base64_str[i] != '=')
            break;
        else
            ++padding_num;
    }
    for (int i = 0; i < padding_num; ++i)
        p->pop_back();
    return p;
}

}
