#include "utils/event.h"
#include <gtest/gtest.h>
using namespace Vernon;

struct Event1 {
    int val;
};

class Object1 : public Utils::EventBundle {
public:
    Object1(int v = 0) : v1(v) {}
    Object1(const Object1 &obj) : v1(obj.v1) {}
    Object1(Object1 &&obj) noexcept : v1(obj.v1) {}
    Object1 &operator=(const Object1 &obj) {
        v1 = obj.v1;
        return *this;
    }
    Object1 &operator=(Object1 &&obj) noexcept {
        v1 = obj.v1;
        return *this;
    }
    int &value() { return v1; }

private:
    int v1;
};

struct Event2 {
    float val;
};

class Object2 : public Utils::EventBundle {
public:
    Object2(float v = 0.f) : v2(v) {}
    Object2(const Object2 &obj) : v2(obj.v2) {}
    Object2(Object2 &&obj) noexcept : v2(obj.v2) {}
    Object2 &operator=(const Object2 &obj) {
        v2 = obj.v2;
        return *this;
    }
    Object2 &operator=(Object2 &&obj) noexcept {
        v2 = obj.v2;
        return *this;
    }
    float &value() { return v2; }

private:
    float v2;
};

class DeriveObject1 : public Object1 {
public:
    DeriveObject1(int v = 0) : Object1(v), val(std::make_unique<int>(v)) {}
    int ptrVal() const { return *val; }

private:
    std::unique_ptr<int> val;
};

/// \brief similar with llvm::TypeSwitch, to be refined
template<typename BaseT>
class TypeSwitch {
public:
    template<typename T>
    TypeSwitch(T *val): value(val) {}
    template<typename DeriveT, typename Func>
    TypeSwitch &Case(Func&& func) {
        if (auto dv = dynamic_cast<DeriveT *>(value)) {
            std::forward<Func>(func)(dv);
            _match = true;
        }
        return *this;
    }
    template<typename Func>
    TypeSwitch &Default(Func&& func) {
        if (!_match) {
            std::forward<Func>(func)(value);
        }
        return *this;
    }
private:
    BaseT *value;
    bool _match{false};
};

TEST(EventTest, Communication) {
    Object1 obj1;
    Object2 obj2;
    obj1.addEventHandler<Event1>([&](const Event1 &event) { obj1.value() += event.val; });
    obj2.addEventHandler<Event2>([&](const Event2 &event) { obj2.value() += event.val; });
    obj1.emit(Event1{1});
    // expect
    EXPECT_EQ(obj1.value(), 1);

    obj2.emit(Event2{2.5});
    EXPECT_FLOAT_EQ(obj2.value(), 2.5);

    Utils::EventBundle::connect<Event1>(&obj1, &obj2, [&](const Event1 &event) { obj2.value() += event.val; });
    obj1.emit(Event1{3});
    EXPECT_EQ(obj1.value(), 4);
    EXPECT_FLOAT_EQ(obj2.value(), 5.5);

    Object1 obj1_copy = obj1;
    Object2 obj2_copy = obj2;
    EXPECT_EQ(obj1_copy.value(), 4);
    EXPECT_FLOAT_EQ(obj2_copy.value(), 5.5);

    obj1_copy.emit(Event1{3});
    obj2_copy.emit(Event2{2.5});
    // ecpect no impact
    EXPECT_EQ(obj1_copy.value(), 4);
    EXPECT_FLOAT_EQ(obj2_copy.value(), 5.5);

    DeriveObject1 dv1(2);
    DeriveObject1 dv2 = std::move(dv1);
    std::cout << "dv2= " << dv2.ptrVal() << std::endl;

    TypeSwitch<Utils::EventBundle>(&obj1_copy)
        .Case<Object1>([](Object1 *obj) {
            std::cout << "obj1" << std::endl;
        })
        .Case<Object2>([](Object2 *obj) {
            std::cout << "obj2" << std::endl;
        })
        .Default([](Utils::EventBundle *event) {
            std::cout << "default" << std::endl;
        });
}
