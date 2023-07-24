#include "reflection/class_factory.h"
#include <iostream>
#include <unordered_map>

struct TestClassA {
    TestClassA() { a = -1; }
    TestClassA(int i) { a = i; }
    void print() { std::cout << "a=" << a << std::endl; }
    int a;
};

struct TestClassB {
    TestClassB() {
        a = -1;
        b = -1;
    }
    TestClassB(int i, int j) {
        a = i;
        b = j;
    }
    void print() {
        std::cout << "a=" << a << std::endl;
        std::cout << "b=" << b << std::endl;
    }
    int a;
    int b;
};

void *constructorA() { return new TestClassA(); }

void *constructorB() { return new TestClassB(); }

int main() {
    Vernon::ClassFactory::instance().registerClass("TestClassA", constructorA);
    Vernon::ClassFactory::instance().registerClass("TestClassB", constructorB);
    TestClassA *cls_a = Vernon::ClassFactory::instance().makeObject<TestClassA>("TestClassA");
    cls_a->print();
    delete cls_a;
    TestClassB *cls_b = Vernon::ClassFactory::instance().makeObject<TestClassB>("TestClassB");
    cls_b->print();
    delete cls_b;
    return 0;
}
