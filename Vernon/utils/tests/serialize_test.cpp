#include "utils/serialization.h"
#include <array>
#include <filesystem>
#include <gtest/gtest.h>
#include <iostream>

using namespace vernon;

class BaseA {
public:
    virtual void serialize(BinarySerializer &s) const { s << a_; }
    virtual void serialize(nlohmann::json &val) const { vernon::serialize(val, "a", a_); }
    virtual void deserialize(vernon::BinaryDeserializer &s) { s >> a_; }
    virtual void deserialize(nlohmann::json &val) { vernon::deserialize(val, "a", a_); }
    virtual void print() { std::cout << "a = " << a_ << std::endl; }
    i32 getA() const { return a_; }

private:
    i32 a_{1};
};

class DeriveB : public BaseA {
public:
    void serialize(vernon::BinarySerializer &s) const override {
        BaseA::serialize(s);
        s << b_;
    }
    void serialize(nlohmann::json &val) const override {
        BaseA::serialize(val);
        vernon::serialize(val, "b", b_);
    }
    void deserialize(vernon::BinaryDeserializer &s) override {
        BaseA::deserialize(s);
        s >> b_;
    }
    void deserialize(nlohmann::json &val) override {
        BaseA::deserialize(val);
        vernon::deserialize(val, "b", b_);
    }
    void print() override {
        BaseA::print();
        std::cout << "b = " << b_ << std::endl;
    }
    i32 getB() const { return b_; }

private:
    i32 b_{66};
};

TEST(SerializeTest, SerializerAndDeserializer) {
    // 1. binary serializer and deserializer test
    // serialize 2-level stl vector
    std::vector<std::vector<i32>> vector_level_2(2);
    vector_level_2[0] = std::vector<i32>{12, 3, 2};
    vector_level_2[1] = std::vector<i32>{1, 3, 33, 22};
    vernon::BinarySerializer serializer;
    serializer << vector_level_2;
    std::cout << "binary size = " << serializer.str().size() << std::endl;
    // deserialize 2-level stl vector
    vernon::BinaryDeserializer deserialier(serializer.str());
    std::vector<std::vector<int>> vector_level_2_new;
    deserialier >> vector_level_2_new;
    for (u32 i = 0; i < vector_level_2_new.size(); ++i) {
        for (u32 j = 0; j < (int)vector_level_2_new[i].size(); ++j) {
            std::cout << vector_level_2_new[i][j] << " ";
            // check element
            EXPECT_EQ(vector_level_2[i][j], vector_level_2_new[i][j]);
        }
        std::cout << std::endl;
    }
    // serialize pointer
    serializer.reset();
    auto a = std::make_unique<BaseA>();
    serializer << *a;
    std::cout << "binary size = " << serializer.str().size() << std::endl;
    // deserialize base class
    deserialier.reset(serializer.str());
    BaseA new_a;
    deserialier >> new_a;
    new_a.print();
    EXPECT_EQ(a->getA(), new_a.getA());
    // serialize derive class
    serializer.reset();
    DeriveB b;
    BaseA &base_b = b;
    serializer << base_b;
    std::cout << "binary size = " << serializer.str().size() << std::endl;
    // deserialize derive class
    deserialier.reset(serializer.str());
    DeriveB new_b;
    deserialier >> new_b;
    new_b.print();
    EXPECT_EQ(b.getA(), new_b.getA());
    EXPECT_EQ(b.getB(), new_b.getB());
    // serialize Eigen Matrix
    serializer.reset();
    Eigen::Vector3f vec3(1, 3, 4);
    serializer << vec3;
    std::cout << "binary size = " << serializer.str().size() << std::endl;
    // deserialize Eigen Matrix
    deserialier.reset(serializer.str());
    Eigen::Vector3f new_vec3;
    deserialier >> new_vec3;
    std::cout << new_vec3 << std::endl;
    EXPECT_EQ(vec3, new_vec3);
    // serialize dynamic Eigen Matrix
    serializer.reset();
    Eigen::MatrixXf matrix_dynamic(2, 2);
    matrix_dynamic << 1, 2, 3, 4;
    serializer << matrix_dynamic;
    std::cout << "binary size = " << serializer.str().size() << std::endl;
    // deserialize dynamic Eigen Matrix
    deserialier.reset(serializer.str());
    Eigen::MatrixXf matrix_dynamic_new;
    deserialier >> matrix_dynamic_new;
    std::cout << matrix_dynamic_new << std::endl;
    EXPECT_EQ(matrix_dynamic, matrix_dynamic_new);
    // serialize Eigen Quaternion
    serializer.reset();
    Eigen::Quaternionf qua(2.9, 1.2, 6.7, 7.8);
    serializer << qua;
    std::cout << "binary size = " << serializer.str().size() << std::endl;
    // deserialize Eigen Quaternion
    deserialier.reset(serializer.str());
    Eigen::Quaternionf qua_new;
    deserialier >> qua_new;
    std::cout << qua_new << std::endl;
    EXPECT_EQ(qua, qua_new);
    // 2. json serializer and deserializer test
    const std::string json_path = (std::filesystem::temp_directory_path() / "vernon_serialize_test").string();
    vernon::JsonSerializer json_serializer(json_path);
    // serialize 3-level stl vector
    std::vector<std::vector<std::vector<i32>>> vector_level_3(2);
    vector_level_3[0] = vector_level_2;
    vector_level_3[1] = vector_level_2;
    json_serializer.transferToJson("vector_level_3", vector_level_3);
    // deserialize 3-level stl vector
    vernon::JsonDeserializer json_deserializer(json_path);
    std::vector<std::vector<std::vector<i32>>> vector_level_3_new;
    json_deserializer.transferToObject("vector_level_3", vector_level_3_new);
    for (u32 i = 0; i < vector_level_3_new.size(); ++i) {
        for (u32 j = 0; j < vector_level_3_new[i].size(); ++j) {
            for (u32 k = 0; k < vector_level_3_new[i][j].size(); ++k) {
                std::cout << vector_level_3_new[i][j][k] << " ";
                EXPECT_EQ(vector_level_3[i][j][k], vector_level_3_new[i][j][k]);
            }
            std::cout << std::endl;
        }
        std::cout << std::endl;
    }
    // serialize unordered_map
    json_serializer.reset();
    std::unordered_map<i32, std::vector<i32>> hash_level_2;
    hash_level_2[1] = std::vector<i32>{1, 2, 4};
    hash_level_2[8] = std::vector<i32>{3, 44, 8};
    json_serializer.transferToJson("hash_level_2", hash_level_2);
    // deserialize unordered_map
    std::unordered_map<i32, std::vector<i32>> hash_level_2_new;
    json_deserializer.transferToObject("hash_level_2", hash_level_2_new);
    for (auto it = hash_level_2_new.begin(); it != hash_level_2_new.end(); ++it) {
        i32 key = it->first;
        std::cout << "key=" << key << ", value=";
        for (u32 j = 0; j < it->second.size(); ++j) {
            std::cout << it->second[j] << " ";
            EXPECT_EQ(hash_level_2[key][j], hash_level_2_new[key][j]);
        }
        std::cout << std::endl;
    }
    // serialize base class
    json_serializer.reset();
    json_serializer.transferToJson("A", *a);
    BaseA new_json_a;
    json_deserializer.transferToObject("A", new_json_a);
    new_json_a.print();
    EXPECT_EQ(a->getA(), new_json_a.getA());
    // deserialize derive class
    json_serializer.reset();
    json_serializer.transferToJson("B", base_b);
    DeriveB new_json_b;
    json_deserializer.transferToObject("B", new_json_b);
    new_json_b.print();
    EXPECT_EQ(b.getA(), new_json_b.getA());
    EXPECT_EQ(b.getB(), new_json_b.getB());
}

TEST(SerializeTest, StableSerializer) {
    StableSerializer serializer;
    Eigen::MatrixXf sender_data = Eigen::MatrixXf::Random(256, 256);
    const std::string path = (std::filesystem::temp_directory_path() / "vernon_stable_serializer_test.bin").string();
    serializer.write(path, sender_data);
    StableDeserializer deserializer;

    Eigen::MatrixXf reciever_data;
    deserializer.read(path, reciever_data);
    EXPECT_EQ(sender_data, reciever_data);
}

// Pins the on-disk matrix layout: i32 rows, i32 cols, then one little-endian
// element per cell in Eigen's default column-major order.
// (Assumes a little-endian host, i.e. the x64/ARM targets.)
TEST(SerializeTest, MatrixSerializeColMajorByteLayout) {
    ASSERT_TRUE(hostIsLittleEndian());
    Eigen::MatrixXf m(2, 3);
    m << 1.F, 2.F, 3.F, // row 0
        4.F, 5.F, 6.F;  // row 1

    BinarySerializer s;
    s << m;
    const std::string blob = s.str();

    ASSERT_EQ(blob.size(), (sizeof(i32) * 2) + (6 * sizeof(f32)));
    i32 rows = 0;
    i32 cols = 0;
    std::memcpy(&rows, blob.data(), sizeof(i32));
    std::memcpy(&cols, blob.data() + sizeof(i32), sizeof(i32));
    EXPECT_EQ(rows, 2);
    EXPECT_EQ(cols, 3);

    const std::array<f32, 6> expected{1.F, 4.F, 2.F, 5.F, 3.F, 6.F}; // column-major
    for (std::size_t k = 0; k < expected.size(); ++k) {
        f32 v = 0.F;
        std::memcpy(&v, blob.data() + (sizeof(i32) * 2) + (k * sizeof(f32)), sizeof(f32));
        EXPECT_FLOAT_EQ(v, expected[k]) << "element " << k;
    }

    BinaryDeserializer d(blob);
    Eigen::MatrixXf back;
    d >> back;
    EXPECT_EQ(m, back);

    // u8 matrix round-trip (mirrors layer_weight's element type).
    Eigen::MatrixX<u8> bytes(2, 2);
    bytes << 7, 8, 9, 10;
    BinarySerializer bs;
    bs << bytes;
    BinaryDeserializer bd(bs.str());
    Eigen::MatrixX<u8> bytes_back;
    bd >> bytes_back;
    EXPECT_EQ(bytes, bytes_back);
}

TEST(SerializeTest, FailsOnBytesItCannotHoldInsteadOfReadingOn) {
    BinarySerializer s;
    s << std::vector<f64>{1.0, 2.0};
    BinaryDeserializer whole(s.str());
    std::vector<f64> values;
    whole >> values;
    EXPECT_FALSE(whole.failed());
    EXPECT_EQ(values, (std::vector<f64>{1.0, 2.0}));

    s.reset();
    s << std::string("vernon");
    std::string cut = s.str();
    cut.pop_back();
    BinaryDeserializer string_reader(cut);
    std::string text;
    string_reader >> text;
    EXPECT_TRUE(string_reader.failed());

    s.reset();
    s << i32{1 << 30};
    BinaryDeserializer vector_reader(s.str());
    values.clear();
    vector_reader >> values;
    EXPECT_TRUE(vector_reader.failed());
    EXPECT_TRUE(values.empty());

    s.reset();
    s << Eigen::Vector4f(1.F, 2.F, 3.F, 4.F);
    BinaryDeserializer matrix_reader(s.str());
    Eigen::Vector3f vector3 = Eigen::Vector3f::Zero();
    matrix_reader >> vector3;
    EXPECT_TRUE(matrix_reader.failed());
    EXPECT_EQ(vector3, Eigen::Vector3f::Zero());

    s.reset();
    s << std::vector<i32>{1, 2} << std::vector<i32>{3};
    BinaryDeserializer map_reader(s.str());
    std::map<i32, i32> map;
    map_reader >> map;
    EXPECT_TRUE(map_reader.failed());
    EXPECT_TRUE(map.empty());
}
