#include "math/rational.h"
#include <any>
#include <complex>
#include <iostream>
#include <memory>
#include <type_traits>
#include <typeindex>
#include <unordered_map>

struct TestClass {
    TestClass() { val = 0; }
    TestClass(int value) : val(value) {}
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> TestClass operator+(T v) {
        return TestClass(val + v);
    }
    TestClass operator+(const TestClass &v) { return TestClass(val + v.val); }
    virtual std::shared_ptr<TestClass> clone() const { return std::make_shared<TestClass>(*this); }
    virtual void print() const { std::cout << "Test Class: " << val << std::endl; }
    int val;
};

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
TestClass operator+(T val, const TestClass &v) {
    return TestClass(val + v.val);
}

struct TestDerive : public TestClass {
    TestDerive(int a, int b) : TestClass(a) { key = b; }
    std::shared_ptr<TestClass> clone() const override { return std::make_shared<TestDerive>(*this); }
    void print() const override { std::cout << "Test Derive: " << val << ", " << key << std::endl; }
    int key;
};

struct TestFinal : public TestDerive {
    TestFinal(int a, int b, int c) : TestDerive(a, b) { bonus = c; }
    std::shared_ptr<TestClass> clone() const override { return std::make_shared<TestFinal>(*this); }
    void print() const override { std::cout << "Test Final: " << val << ", " << key << ", " << bonus << std::endl; }
    int bonus;
};

struct TestManager : public TestClass {
    TestManager(const TestClass &tc) { obj = tc.clone(); }
    void print() const { obj->print(); }
    TestManager operator+(const TestManager &v) { return TestClass(v); }
    std::shared_ptr<TestClass> obj;
};

void print(const TestManager &m) { m.print(); }

int main() {
    TestClass t(10);
    TestClass add = t + 8;
    TestClass add1 = 8 + t;
    TestClass add2 = add + t;
    TestDerive k(1, 2);
    print(k);
    print(add2);
    print(TestFinal(1, 2, 3));
    Vernon::Math::Number n1(10);
    Vernon::Math::Number n2(11.1f);
    Vernon::Math::Number n3 = n1 * n2;
    std::cout << "type=" << n3.type << std::endl;
    std::cout << n3.to_string() << std::endl;
    Vernon::Math::Rational<long> q("-50/31");
    std::cout << q.to_string() << std::endl;
    return 0;
}