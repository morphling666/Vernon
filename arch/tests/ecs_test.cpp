#include "arch/ecs/entity_manager.h"
#include <iostream>

struct A : public Vernon::ECS::Component {
    A() {
        a = 5;
        k = new int(2);
        // std::cout << "ctor A" << std::endl;
    }
    A(const A &obj) { *this = obj; }
    A &operator=(const A &obj) {
        a = obj.a;
        k = new int(*obj.k);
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
struct B : public Vernon::ECS::Component {
    friend std::ostream &operator<<(std::ostream &o, const B &obj) {
        o << "B: " << obj.b;
        return o;
    }
    ~B() { std::cout << "dtor B" << std::endl; }
    int b = 0;
};
struct C : public Vernon::ECS::Component {
    friend std::ostream &operator<<(std::ostream &o, const C &obj) {
        o << "C: " << obj.c;
        return o;
    }
    ~C() { std::cout << "dtor C" << std::endl; }
    int c = 0;
};

using ArcheTypeOne = Vernon::ECS::ArcheType<A, B>;
using ArcheTypeTwo = Vernon::ECS::ArcheType<B, C>;

void memcopy_test() {
    std::vector<char> data1;
    std::vector<char> data2;
    int num = 1;
    int size = sizeof(A);
    data1.resize(num * size);
    data2.resize(num * size);
    A *a = new (data1.data()) A;
    memmove(data2.data(), data1.data(), size * num);
    A *moved_a = reinterpret_cast<A *>(data2.data());
    std::cout << *moved_a << std::endl;
    moved_a->~A();
}

class MyClass {
public:
    MyClass(int value) : data(value) {}
    int getData() const { return data; }
    ~MyClass() {}

private:
    int data;
};

int main() {
    // memcopy_test();
    Vernon::ECS::EntityManager manager;
    std::cout << "create entity" << std::endl;
    // std::cout << "component A id=" << Vernon::ECS::getComponentID<A>() << std::endl;
    // std::cout << "component B id=" << Vernon::ECS::getComponentID<B>() << std::endl;
    // std::cout << "component C id=" << Vernon::ECS::getComponentID<C>() << std::endl;
    Vernon::ECS::Entity p1 = manager.createEntity<ArcheTypeOne>();
    Vernon::ECS::Entity p2 = manager.createEntity<ArcheTypeTwo>();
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
    void *raw = malloc(sizeof(MyClass));
    MyClass *obj = new (raw) MyClass(42);
    MyClass &ref_obj = *reinterpret_cast<MyClass *>(raw);
    int data = ref_obj.getData();
    std::cout << "ref addr=" << &ref_obj << std::endl;
    std::cout << "obj addr=" << obj << std::endl;
    obj->~MyClass();
    free(raw);
    return 0;
}