#include "utils/rec_base.hpp"
#include "utils/result.hpp"
#include <gtest/gtest.h>
using namespace vernon;

class A {
public:
    A(int a) : v(a) {}
    A(const A &a) : v(a.v) { std::cout << "copy" << std::endl; }
    // A(const A &a) = delete;
    A(A &&a) noexcept : v(a.v) { std::cout << "move" << std::endl; }
    A &operator=(const A &a) {
        std::cout << "assign copy" << std::endl;
        v = a.v;
        return *this;
    }
    // A &operator=(const A &a) = delete;
    A &operator=(A &&a) noexcept {
        std::cout << "assign move" << std::endl;
        v = a.v;
        return *this;
    }
    const int &value() const { return v; }
    int &value() { return v; }

protected:
    int v;
};

class B {
public:
    B(int val) : a(val) {}
    Result<const A &, std::string> value() const { return vernon::Ok<const A &>(a); }
    Result<std::reference_wrapper<A>, std::string> value() { return vernon::Ok(std::ref(a)); }
    void print() const { std::cout << "a=" << a.value() << std::endl; }

protected:
    A a;
};

TEST(RecBaseTest, TypeContainer) {
    utils::TypeContainer<A, B, int> container;
    auto id1 = container.insert<A>(2);
    auto id3 = container.insert<B>(4);
    auto id2 = container.insert<int>(1);
    std::cout << "before iterator" << std::endl;
    for (auto &v : container) {
        if (std::holds_alternative<A>(v)) {
            std::cout << "get A: " << std::get<A>(v).value() << std::endl;
        } else if (std::holds_alternative<int>(v)) {
            std::cout << "get int: " << std::get<int>(v) << std::endl;
        } else if (std::holds_alternative<B>(v)) {
            std::cout << "get B: " << std::get<B>(v).value().unwrap().get().value() << std::endl;
        }
    }

    container.erase(id1);
    container.erase(container.begin());
    for (auto &v : container) {
        if (std::holds_alternative<A>(v)) {
            std::cout << "get A: " << std::get<A>(v).value() << std::endl;
        } else if (std::holds_alternative<int>(v)) {
            std::cout << "get int: " << std::get<int>(v) << std::endl;
        } else if (std::holds_alternative<B>(v)) {
            std::cout << "get B: " << std::get<B>(v).value().unwrap().get().value() << std::endl;
        }
    }
}

TEST(RecBaseTest, TypeSet) {
    utils::TypeSet<A, int, float> set;
    set.emplace<A>(1);
    set.emplace<float>(3.0);
    std::cout << "get A: " << set.get<A>()->value() << std::endl;
    std::cout << "get float: " << set.get<float>() << std::endl;
    set.erase<float>();
    std::cout << "get A: " << set.get<A>()->value() << std::endl;
}