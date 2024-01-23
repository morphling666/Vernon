#include "utils/memento.h"

#include <iostream>
using namespace Vernon;

class A {
public:
    A() : _val(0) {}
    void add(int v) { _val += v; }
    const int &val() const { return _val; }
    friend std::ostream &operator<<(std::ostream &o, const A &a) {
        o << a._val;
        return o;
    }

private:
    int _val;
};

int main() {
    CareTaker care_taker;
    A a;
    a.add(5);
    a.add(6);
    auto undo_1 = [&a]() { a.add(-5); };
    auto revert_1 = [&a]() { a.add(5); };
    auto redo_1 = [&a]() { a.add(5); };
    care_taker.push(Action(undo_1, revert_1, redo_1));
    auto undo_2 = [&a]() { a.add(-6); };
    auto revert_2 = [&a]() { a.add(6); };
    auto redo_2 = [&a]() { a.add(6); };
    care_taker.push(Action(undo_2, revert_2, redo_2));
    std::cout << "val=" << a << std::endl;
    care_taker.redo();
    std::cout << "val=" << a << std::endl;
    care_taker.redo();
    std::cout << "val=" << a << std::endl;
    care_taker.undo();
    std::cout << "val=" << a << std::endl;
    // care_taker.redo();
    care_taker.revert();
    std::cout << "val=" << a << std::endl;
    care_taker.undo();
    std::cout << "val=" << a << std::endl;
    care_taker.undo();
    std::cout << "val=" << a << std::endl;
    return 0;
}