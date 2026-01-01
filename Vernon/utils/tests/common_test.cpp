#include "utils/common.hpp"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"
#include "utils/utils.h"
#include <gtest/gtest.h>
#include <iostream>

using namespace vernon;

template <typename T> using BorrowMut = std::reference_wrapper<T>;
template <typename T> using Borrow = std::reference_wrapper<const T>;

class A {
public:
    A() = default;
    A(int v) : val(v) {}
    [[nodiscard]] Result<int, std::string> divide(int v) const {
        if (!val.has_value()) {
            return Err<std::string>("value hasn't been inited");
        }
        if (v == 0) {
            return Err<std::string>("divide by zero");
        }
        return Ok(val.unwrap() / v);
    }
    [[nodiscard]] Option<int> value() const { return val; }
    void setValue(int value) { val = value; }
    friend std::ostream &operator<<(std::ostream &o, const A &a) {
        if (a.val.has_value()) {
            o << a.val.unwrap();
        } else {
            o << "value hasn't been inited";
        }
        o << std::endl;
        return o;
    }
    Option<int> val;
};

TEST(StringUtilsTest, FormatAndPrint) {
    std::string str = "  kk   jj  s  w  ";
    std::vector<ConstView<std::string>> res = split<std::string>(str, "jj");
    EXPECT_EQ(res.size(), 2);
    EXPECT_EQ(res[0].toValue(), "  kk   ");
    EXPECT_EQ(res[1].toValue(), "  s  w  ");

    std::string number = "  0.1   0.2  0.3  ";
    std::vector<ConstView<std::string>> pos = split<std::string>(number, " ");
    EXPECT_EQ(pos.size(), 3);
    EXPECT_EQ(pos[0].toValue(), "0.1");
    EXPECT_EQ(pos[1].toValue(), "0.2");
    EXPECT_EQ(pos[2].toValue(), "0.3");

    std::cout << utils::format("{},{},{}", 0, 2, 3) << std::endl;
    utils::print("{}{}{}{}\n", 3, 4, A());
}

TEST(OptionTest, OptionCheck) {
    A a;
    EXPECT_EQ(a.value().has_value(), false);
    Option<int> default_val = a.value().or_else([&]() { return 20; });
    EXPECT_EQ(default_val.unwrap(), 20);
    a.setValue(10);
    Option<int> half_val = a.value().and_then<int>([&](int v) { return v / 2; });
    int val = a.value().expect("no value in a");
    EXPECT_EQ(half_val.value(), 5);
    EXPECT_EQ(val, 10);
}

TEST(ResultTest, ResultCheck) {
    A a(10);
    EXPECT_EQ(a.divide(5).unwrap(), 2);
    EXPECT_EQ(a.divide(0).is_err(), true);
}

TEST(CommonTest, Subsets) {
    std::vector<int> items = {1, 2, 3, 4, 5};

    auto all = utils::subsets(items.begin(), items.end(), false); // false = skip empty subset
    int elem_size = items.size();
    EXPECT_EQ(all.size(), (1UL << elem_size) - 1);
    all = utils::subsets(items.begin(), items.end());
    EXPECT_EQ(all.size(), (1UL << elem_size));
}

TEST(UUIDTest, V4Generator) {
    int num = 1000000;
    std::unordered_set<std::string> uuids;
    for (int i = 0; i < num; ++i) {
        uuids.insert(generateUUIDv4());
    }
    EXPECT_EQ(uuids.size(), num);
}

TEST(DataTypeTest, BuiltinType) {
    // unsigned
    EXPECT_EQ(data_type_v<u8>, DataType::U8);
    EXPECT_EQ(data_type_v<u16>, DataType::U16);
    EXPECT_EQ(data_type_v<u32>, DataType::U32);
    EXPECT_EQ(data_type_v<u64>, DataType::U64);
    EXPECT_EQ(data_type_v<usize>, DataType::USize);
    // sign
    EXPECT_EQ(data_type_v<i8>, DataType::I8);
    EXPECT_EQ(data_type_v<i16>, DataType::I16);
    EXPECT_EQ(data_type_v<i32>, DataType::I32);
    EXPECT_EQ(data_type_v<i64>, DataType::I64);
    EXPECT_EQ(data_type_v<isize>, DataType::ISize);
    // float-point
    EXPECT_EQ(data_type_v<f32>, DataType::F32);
    EXPECT_EQ(data_type_v<f64>, DataType::F64);
    // alias
    EXPECT_EQ(data_type_v<unsigned short>, DataType::U16);
    EXPECT_EQ(data_type_v<unsigned>, DataType::U32);
    EXPECT_EQ(data_type_v<unsigned long>, DataType::USize);
    EXPECT_EQ(data_type_v<unsigned long long>, DataType::U64);
    EXPECT_EQ(data_type_v<short>, DataType::I16);
    EXPECT_EQ(data_type_v<int>, DataType::I32);
    EXPECT_EQ(data_type_v<long>, DataType::ISize);
    EXPECT_EQ(data_type_v<long long>, DataType::I64);
    EXPECT_EQ(data_type_v<float>, DataType::F32);
    EXPECT_EQ(data_type_v<double>, DataType::F64);
}
