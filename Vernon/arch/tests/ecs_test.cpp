#include "arch/ecs/entity_manager.h"
#include <gtest/gtest.h>
#include <iostream>

using namespace vernon::ecs;

class A {
public:
    A() {}
    A(int a) : _a(a) {
        // std::cout<<"ctor a:"<<_a<<std::endl;
    }
    friend std::ostream &operator<<(std::ostream &o, const A &a) {
        o << "a=" << a._a << std::endl;
        return o;
    }

private:
    int _a;
};

class B {
public:
    B() : _b(0) {}
    B(float b) : _b(b) {}
    friend std::ostream &operator<<(std::ostream &o, const B &b) {
        o << "b=" << b._b << std::endl;
        return o;
    }

private:
    float _b;
};

class C {
public:
    C() : _name("") {}
    C(const std::string &name) : _name(name) {}
    friend std::ostream &operator<<(std::ostream &o, const C &c) {
        o << "c=" << c._name << std::endl;
        return o;
    }

private:
    std::string _name;
};

using Object = ArcheType<A, B>;

TEST(ECSTest, ComponentOperation) {
    Entity entity = Entity::createEntity<Object>().initComponent<B>(2.0).build();
    std::cout << "create end" << std::endl;
    entity.setComponent<A>(10);
    std::cout << "A:" << entity.getComponent<A>() << std::endl;
    entity.addComponent<C>("abc");
    std::vector<Entity> v;
    v.emplace_back(entity);
    // v.push_back(entity);
    Query<const B &, C &>::withAll<A>(v.begin(), v.end(), [](const B &b, C &c) {
        std::cout << "will all: ";
        std::cout << "B:" << b;
        std::cout << "C:" << c;
    });
    Query<B &>::withAny<A, C>(v.begin(), v.end(), [](B &b) {
        std::cout << "will any: ";
        std::cout << "B:" << b;
    });
    Query<A &, B &>::withNone<int>(v.begin(), v.end(), [](A &a, B &b) {
        std::cout << "will none: ";
        std::cout << "A:" << a;
        std::cout << "B:" << b;
    });
    entity.removeComponent<A>();
    std::cout << "has A:" << entity.hasComponent<A>() << std::endl;

    Entity centity = entity.clone();
    std::cout << "B:" << centity.getComponent<B>() << std::endl;
    std::cout << "C:" << centity.getComponent<C>() << std::endl;
}