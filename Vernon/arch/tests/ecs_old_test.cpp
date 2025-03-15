#include "arch/ecs_old/entity_manager.h"
#include <gtest/gtest.h>
#include <iostream>

struct A : public vernon::ecs::Component {
    A() {
        a = 5;
        k = new int(2);
        std::cout << "ctor A" << std::endl;
    }
    A(const A &obj) { *this = obj; }
    A &operator=(const A &obj) {
        a = obj.a;
        if (k)
            free(k);
        k = NULL;
        if (obj.k) {
            k = new int(*obj.k);
        }
        return *this;
    }
    friend std::ostream &operator<<(std::ostream &o, const A &obj) {
        o << "A: " << obj.a << " " << *obj.k;
        return o;
    }
    ~A() {
        std::cout << "dtor A" << std::endl;
        delete k;
    }
    int a = 0;
    int *k = NULL;
};
struct B : public vernon::ecs::Component {
    B() { std::cout << "ctor B" << std::endl; }
    friend std::ostream &operator<<(std::ostream &o, const B &obj) {
        o << "B: " << obj.b;
        return o;
    }
    ~B() { std::cout << "dtor B" << std::endl; }
    int b = 0;
};
struct C : public vernon::ecs::Component {
    C() { std::cout << "ctor C" << std::endl; }
    friend std::ostream &operator<<(std::ostream &o, const C &obj) {
        o << "C: " << obj.c;
        return o;
    }
    ~C() { std::cout << "dtor C" << std::endl; }
    int c = 0;
};

using ArcheTypeOne = vernon::ecs::ArcheType<A, B>;
using ArcheTypeTwo = vernon::ecs::ArcheType<B, C>;

class MyClass {
public:
    MyClass(int value) : data(value) {}
    int getData() const { return data; }
    ~MyClass() {}

private:
    int data;
};

void traverseTest() {
    vernon::ecs::EntityManager manager;
    std::vector<vernon::ecs::Entity> entities = manager.createEntity<ArcheTypeOne>(10);
    manager.forEach(entities.begin(), entities.end(), [&manager](vernon::ecs::Entity entity) {
        manager.getComponent<A>(entity).a = 2 * entity;
        manager.getComponent<B>(entity).b = 3 * entity;
    });
    for (auto &entity : entities) {
        std::cout << "A=" << manager.getComponent<A>(entity) << ", B=" << manager.getComponent<B>(entity) << std::endl;
    }
    manager.hasAllComponent<A, B>(entities.begin(), entities.end(), [](A &a, B &b) {
        a = A();
        b = B();
    });
    for (auto &entity : entities) {
        std::cout << "A=" << manager.getComponent<A>(entity) << ", B=" << manager.getComponent<B>(entity) << std::endl;
    }
    manager.hasAnyComponent<B, C>(entities.begin(), entities.end(), [&manager](vernon::ecs::Entity entity) {
        manager.getComponent<A>(entity).a = 3 * entity;
        manager.getComponent<B>(entity).b = 4 * entity;
    });
    for (auto &entity : entities) {
        std::cout << "A=" << manager.getComponent<A>(entity) << ", B=" << manager.getComponent<B>(entity) << std::endl;
    }
    manager.hasNoneComponent<C, MyClass>(entities.begin(), entities.end(), [&manager](vernon::ecs::Entity entity) {
        manager.getComponent<A>(entity).a = 4 * entity;
        manager.getComponent<B>(entity).b = 5 * entity;
    });
    for (auto &entity : entities) {
        std::cout << "A=" << manager.getComponent<A>(entity) << ", B=" << manager.getComponent<B>(entity) << std::endl;
    }
    manager.hasNoneComponent<A, B>(entities.begin(), entities.end(), [&manager](vernon::ecs::Entity entity) {
        manager.getComponent<A>(entity).a = 10 * entity;
        manager.getComponent<B>(entity).b = 12 * entity;
    });
    for (auto &entity : entities) {
        std::cout << "A=" << manager.getComponent<A>(entity) << ", B=" << manager.getComponent<B>(entity) << std::endl;
    }
}

void basicTest() {
    vernon::ecs::EntityManager manager;
    std::cout << "create entity" << std::endl;
    vernon::ecs::Entity p1 = manager.createEntity<ArcheTypeOne>();
    vernon::ecs::Entity p2 = manager.createEntity<ArcheTypeTwo>();
    std::cout << "component test" << std::endl;
    manager.getComponent<A>(p1).a = 1;
    manager.getComponent<B>(p1).b = 2;
    std::cout << "p1 A=" << manager.getComponent<A>(p1) << ",p1 B=" << manager.getComponent<B>(p1) << std::endl;
    manager.addComponent<C>(p1);
    manager.getComponent<C>(p1).c = 10;
    std::cout << "p1 A=" << manager.getComponent<A>(p1) << ",p1 B=" << manager.getComponent<B>(p1)
              << ",p1 C=" << manager.getComponent<C>(p1) << std::endl;
    manager.removeComponent<A>(p1);
    std::cout << "p1 B=" << manager.getComponent<B>(p1) << ",p1 C=" << manager.getComponent<C>(p1) << std::endl;
    manager.getComponent<B>(p2).b = 3;
    manager.getComponent<C>(p2).c = 4;
    std::cout << "p2 B=" << manager.getComponent<B>(p2) << ",p2 C=" << manager.getComponent<C>(p2) << std::endl;
    manager.deleteEntity(p1);
    manager.deleteEntity(p2);
}

TEST(ECSOldTest, ECSFunctionality) {
    basicTest();
    traverseTest();
}