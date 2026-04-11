#include "utils/base64.h"
#include <gtest/gtest.h>
#include <string>

using namespace vernon;

TEST(Base64Test, EncodeAndDecode) {
    utils::Base64 base64;
    std::vector<u8> plain = {'A', 'B'};
    std::vector<u8> enc = base64.encode(plain.data(), plain.size());
    std::vector<u8> encode_chars = {'Q', 'U', 'I', '='};
    for (usize i = 0; i < enc.size(); ++i) {
        EXPECT_EQ(encode_chars[i], enc[i]);
    }
    std::vector<u8> dec = base64.decode(enc.data(), enc.size());
    for (usize i = 0; i < dec.size(); ++i) {
        EXPECT_EQ(plain[i], dec[i]);
    }
}

TEST(Base64Test, EncodeDoesNotMutateInput) {
    utils::Base64 base64;
    std::vector<u8> plain = {'A', 'B'};
    usize orig_size = plain.size();
    (void)base64.encode(plain.data(), plain.size());
    EXPECT_EQ(plain.size(), orig_size);
    EXPECT_EQ(plain[0], 'A');
    EXPECT_EQ(plain[1], 'B');
}

TEST(Base64Test, DecodeStringOverload) {
    utils::Base64 base64;
    std::string enc_str = "QUI=";
    std::vector<u8> dec = base64.decode(enc_str.data(), enc_str.size());
    ASSERT_GE(dec.size(), 2u);
    EXPECT_EQ(dec[0], 'A');
    EXPECT_EQ(dec[1], 'B');
}

TEST(Base64Test, RoundTripThreeBytes) {
    utils::Base64 base64;
    std::vector<u8> plain = {'M', 'a', 'n'};
    std::vector<u8> enc = base64.encode(plain.data(), plain.size());
    std::vector<u8> dec = base64.decode(enc.data(), enc.size());
    EXPECT_EQ(dec, plain);
}

TEST(Base64Test, RoundTripSingleByte) {
    utils::Base64 base64;
    std::vector<u8> plain = {'A'};
    std::vector<u8> enc = base64.encode(plain.data(), plain.size());
    std::vector<u8> dec = base64.decode(enc.data(), enc.size());
    EXPECT_EQ(dec.size(), 1u);
    EXPECT_EQ(dec[0], 'A');
}
