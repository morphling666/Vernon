#include "math/rational.h"
#include "pybind11/embed.h"
#include <any>
#include <complex>
#include <iostream>
#include <memory>
#include <type_traits>
#include <typeindex>
#include <unordered_map>
namespace py = pybind11;
struct TestClass {
    TestClass() { val = 0; }
    TestClass(int value) : val(value) {}
    TestClass(const TestClass &tc) {
        val = tc.val;
        std::cout << "Test Class copy " << std::endl;
    }
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> TestClass operator+(T v) {
        return TestClass(val + v);
    }
    TestClass operator+(const TestClass &v) { return TestClass(val + v.val); }
    virtual std::shared_ptr<TestClass> clone() const { return std::make_shared<TestClass>(*this); }
    virtual void print() const { std::cout << "Test Class: " << val << std::endl; }
    int val;
    virtual ~TestClass() {}
};

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
TestClass operator+(T val, const TestClass &v) {
    return TestClass(val + v.val);
}

struct TestDerive : public TestClass {
    TestDerive() {}
    TestDerive(int a, int b) : TestClass(a) { key = b; }
    TestDerive(const TestDerive &tc) {
        val = tc.val;
        key = tc.key;
        std::cout << "Test Derive copy " << std::endl;
    }
    std::shared_ptr<TestClass> clone() const override { return std::make_shared<TestDerive>(*this); }
    void print() const override { std::cout << "Test Derive: " << val << ", " << key << std::endl; }
    int key;
};

struct TestFinal : public TestDerive {
    TestFinal(int a, int b, int c) : TestDerive(a, b) { bonus = c; }
    TestFinal(const TestFinal &tc) {
        val = tc.val;
        key = tc.key;
        bonus = tc.bonus;
        std::cout << "Test Final copy " << std::endl;
    }
    std::shared_ptr<TestClass> clone() const override { return std::make_shared<TestFinal>(*this); }
    void print() const override { std::cout << "Test Final: " << val << ", " << key << ", " << bonus << std::endl; }
    int bonus;
};

struct TestManager : public TestClass {
    TestManager(const TestClass &tc) { obj = tc.clone(); }
    TestManager(TestManager &&tm) { obj = tm.obj; }
    template <typename T> std::shared_ptr<T> cast() { return std::dynamic_pointer_cast<T>(obj); }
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
    py::initialize_interpreter();
    {
        auto math = py::module::import("math");
        auto resultobj = math.attr("sqrt")(2);
        double result = resultobj.cast<double>();
        std::cout << "pybind res=" << result << std::endl;
        auto sympy = py::module::import("sympy");
        auto x = sympy.attr("Symbol")("x");
        auto t = sympy.attr("Symbol")("t");
        auto expr = sympy.attr("Pow")(2, sympy.attr("sin")(x)) + sympy.attr("Pow")(sympy.attr("cos")(x), 2);
        auto expr1 = sympy.attr("Function")("x")(t);
        auto diff = sympy.attr("diff")(expr1, t);
        auto diff2 = sympy.attr("diff")(diff, t);
        // std::string res_str = py::str(diff);
        std::string res_str = py::str(diff2);
        std::cout << "expr=" << res_str << std::endl;
    }
    py::finalize_interpreter();
    TestManager m1(add);
    TestManager m2(add2);
    std::cout << "begin move" << std::endl;
    TestManager m3(std::move(m1));
    TestClass tc = *m3.cast<TestClass>();
    tc.print();
    return 0;
}