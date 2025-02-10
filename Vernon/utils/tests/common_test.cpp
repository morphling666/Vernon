#include "utils/common.hpp"
#include <gtest/gtest.h>
#include <iostream>
using namespace Vernon;
class A {
public:
    A(int v = 10) : val(v) {}
    [[nodiscard]] Result<int, std::string> divide(int v) const {
        if (v == 0) {
            return Err<std::string>("divide by zero");
        }
        return Ok(val / v);
    }
    friend std::ostream &operator<<(std::ostream &o, const A &a) {
        o << a.val;
        return o;
    }
    int val;
};

TEST(StringUtilsTest, FormatAndPrint) {
    std::string str = "  kk   jj  s  w  ";
    std::vector<ConstView<std::string>> res = split<std::string>(str, "jj");
    for (int i = 0; i < res.size(); ++i)
        std::cout << i << ", " << res[i].toValue() << std::endl;
    std::cout << Utils::format("{},{},{}", 0, 2, 3) << std::endl;
    Utils::print("{}{}{}{}\n", 3, 4, A());
}

TEST(ResultTest, ResultCheck) {
    A a(10);
    EXPECT_EQ(a.divide(5).unwrap(), 2);
    EXPECT_EQ(a.divide(0).err(), true);
}
