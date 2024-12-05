#include "utils/common.hpp"
#include "utils/string_utils.h"
#include <gtest/gtest.h>
#include <iostream>
using namespace Vernon;
class A {
public:
    A() : val(10) {}
    friend std::ostream &operator<<(std::ostream &o, const A &a) {
        o << a.val;
        return o;
    }
    int val;
};

class B {
public:
    B() : size(0), bin(nullptr) { Utils::print("ctor\n"); }
    B(const B &b) {
        size = b.size;
        if (bin) {
            delete bin;
            bin = nullptr;
        }
        if (size) {
            bin = new int[size];
            for (int i = 0; i < size; ++i)
                bin[i] = b.bin[i];
        }
        Utils::print("copy ctor\n");
    }
    B(B &&b) {
        size = b.size;
        bin = b.bin;
        b.bin = nullptr;
        Utils::print("move ctor\n");
    }
    ~B() {
        if (bin)
            delete bin;
        Utils::print("dtor\n");
    }
    void assign_data(const std::vector<int> &data) {
        size = data.size();
        if (bin) {
            delete bin;
            bin = nullptr;
        }
        if (size) {
            bin = new int[size];
            for (int i = 0; i < size; ++i)
                bin[i] = data[i];
        }
    }
    void print() {
        for (int i = 0; i < size; ++i) {
            Utils::print("data[{}]={}\n", i, bin[i]);
        }
    }

private:
    int *bin;
    int size;
};

B createB(const std::vector<int> &data) {
    B b;
    b.assign_data(data);
    return b;
}

TEST(StringUtilsTest, FormatAndPrint) {
    std::string str = "  kk   jj  s  w  ";
    std::vector<ConstView<std::string>> res = split<std::string>(str, "jj");
    for (int i = 0; i < res.size(); ++i)
        std::cout << i << ", " << res[i].toValue() << std::endl;
    std::cout << Utils::format("{},{},{}", 0, 2, 3) << std::endl;
    Utils::print("{}{}{}{}\n", 3, 4, A());
    std::vector<int> a = {1, 2, 3, 4};
    B b = createB(a);
    b.print();
}
