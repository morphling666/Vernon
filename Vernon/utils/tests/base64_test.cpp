#include "utils/base64.h"
#include <gtest/gtest.h>

using namespace std;
using namespace vernon;

class Base64Test : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    Base64Test() {}
    utils::Base64 base64;
};

TEST_F(Base64Test, EncodeAndDecode) {
    vector<u8> plain = {'A', 'B'};
    vector<u8> enc = base64.encode(plain.data(), plain.size());
    vector<u8> encode_chars = {'Q', 'U', 'I', '='};
    for (usize i = 0; i < enc.size(); ++i) {
        EXPECT_EQ(encode_chars[i], enc[i]);
    }
    vector<u8> dec = base64.decode(enc.data(), enc.size());
    for (usize i = 0; i < dec.size(); ++i) {
        EXPECT_EQ(plain[i], dec[i]);
    }
}

TEST_F(Base64Test, EncodeDoesNotMutateInput) {
    vector<u8> plain = {'A', 'B'};
    usize orig_size = plain.size();
    (void)base64.encode(plain.data(), plain.size());
    EXPECT_EQ(plain.size(), orig_size);
    EXPECT_EQ(plain[0], 'A');
    EXPECT_EQ(plain[1], 'B');
}

TEST_F(Base64Test, DecodeStringOverload) {
    string enc_str = "QUI=";
    vector<u8> dec = base64.decode(enc_str.data(), enc_str.size());
    ASSERT_GE(dec.size(), 2u);
    EXPECT_EQ(dec[0], 'A');
    EXPECT_EQ(dec[1], 'B');
}

TEST_F(Base64Test, RoundTripThreeBytes) {
    vector<u8> plain = {'M', 'a', 'n'};
    vector<u8> enc = base64.encode(plain.data(), plain.size());
    vector<u8> dec = base64.decode(enc.data(), enc.size());
    EXPECT_EQ(dec, plain);
}

TEST_F(Base64Test, RoundTripSingleByte) {
    vector<u8> plain = {'A'};
    vector<u8> enc = base64.encode(plain.data(), plain.size());
    vector<u8> dec = base64.decode(enc.data(), enc.size());
    EXPECT_EQ(dec.size(), 1u);
    EXPECT_EQ(dec[0], 'A');
}
