#include "utils/memento.h"
#include <gtest/gtest.h>
#include <iostream>
using namespace Vernon;

class Memento {
public:
    Memento() : _val(0) {}
    void add(int v) { _val += v; }
    friend std::ostream &operator<<(std::ostream &o, const Memento &a) {
        o << a._val;
        return o;
    }
    int value() const { return _val; }

private:
    int _val;
};

class MementoTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    MementoTest() = default;
    CareTaker care_taker;
};

TEST_F(MementoTest, RedoAndUndo) {
    Memento a;
    a.add(5);
    a.add(6);
    auto undo_1 = [&a]() { a.add(-5); };
    auto revert_1 = [&a]() { a.add(5); };
    auto redo_1 = [&a]() { a.add(5); };
    care_taker.push(Action{undo_1, revert_1, redo_1});
    auto undo_2 = [&a]() { a.add(-6); };
    auto revert_2 = [&a]() { a.add(6); };
    auto redo_2 = [&a]() { a.add(6); };
    care_taker.push(Action{undo_2, revert_2, redo_2});
    // init value is 5 + 6
    EXPECT_EQ(a.value(), 11);
    // redo: add 6
    care_taker.redo();
    EXPECT_EQ(a.value(), 17);
    // redo: add 6
    care_taker.redo();
    EXPECT_EQ(a.value(), 23);
    // undo: cancel add 6, equal to minus 6
    care_taker.undo();
    EXPECT_EQ(a.value(), 17);
    // care_taker.redo();
    // revert: cancel undo, equal to add 6
    care_taker.revert();
    EXPECT_EQ(a.value(), 23);
    // undo: cancel add 6
    care_taker.undo();
    EXPECT_EQ(a.value(), 17);
    // undo: cancel add 6
    care_taker.undo();
    EXPECT_EQ(a.value(), 11);
    // undo: cancel add 6
    care_taker.undo();
    EXPECT_EQ(a.value(), 5);
    // undo: cancel add 5
    care_taker.undo();
    EXPECT_EQ(a.value(), 0);
}
