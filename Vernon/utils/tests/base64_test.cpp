#include "utils/base64.h"
#include <any>
#include <functional>
#include <gtest/gtest.h>
#include <iostream>
#include <typeindex>
#include <unordered_map>
using namespace std;
using namespace Vernon;

class Base64Test : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    Base64Test() {}
    Utils::Base64 base64;
};

TEST_F(Base64Test, EncodeAndDecode) {
    vector<uint8_t> plain = {'A', 'B'};
    unique_ptr<vector<uint8_t>> enc = base64.encode(plain);
    vector<uint8_t> encode_chars = {'Q', 'U', 'I', '='};
    for (size_t i = 0; i < enc->size(); ++i) {
        EXPECT_EQ(encode_chars[i], enc->at(i));
    }
    unique_ptr<vector<uint8_t>> dec = base64.decode(*enc);
    for (size_t i = 0; i < dec->size(); ++i) {
        EXPECT_EQ(plain[i], dec->at(i));
    }
}
