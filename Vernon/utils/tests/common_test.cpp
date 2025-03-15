#include "utils/common.hpp"
#include <gtest/gtest.h>
#include <iostream>
#include <typeindex>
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
    for (int i = 0; i < res.size(); ++i)
        std::cout << i << ", " << res[i].toValue() << std::endl;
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
