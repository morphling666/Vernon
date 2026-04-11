#include "utils/memento.h"
#include <gtest/gtest.h>
#include <iostream>
using namespace vernon;

class Adder {
public:
    Adder() : val_(0) {}
    void add(int v) { val_ += v; }
    friend std::ostream &operator<<(std::ostream &o, const Adder &a) {
        o << a.val_;
        return o;
    }
    int value() const { return val_; }

private:
    int val_;
};

class MementoTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    MementoTest() = default;
    Memento memento;
};

TEST_F(MementoTest, RedoAndUndo) {
    Adder adder;
    adder.add(5);
    adder.add(6);
    auto undo_1 = [&adder]() { adder.add(-5); };
    auto revert_1 = [&adder]() { adder.add(5); };
    auto redo_1 = [&adder]() { adder.add(5); };
    memento.push(Action{undo_1, revert_1, redo_1});
    auto undo_2 = [&adder]() { adder.add(-6); };
    auto revert_2 = [&adder]() { adder.add(6); };
    auto redo_2 = [&adder]() { adder.add(6); };
    memento.push(Action{undo_2, revert_2, redo_2});
    // init value is 5 + 6
    EXPECT_EQ(adder.value(), 11);
    // redo: add 6
    memento.redo();
    EXPECT_EQ(adder.value(), 17);
    // redo: add 6
    memento.redo();
    EXPECT_EQ(adder.value(), 23);
    // undo: cancel add 6, equal to minus 6
    memento.undo();
    EXPECT_EQ(adder.value(), 17);
    // redo: cancel undo, equal to add 6
    memento.redo();
    EXPECT_EQ(adder.value(), 23);
    // undo: cancel add 6
    memento.undo();
    EXPECT_EQ(adder.value(), 17);
    // undo: cancel add 6
    memento.undo();
    EXPECT_EQ(adder.value(), 11);
    // undo: cancel add 6
    memento.undo();
    EXPECT_EQ(adder.value(), 5);
    // undo: cancel add 5
    memento.undo();
    EXPECT_EQ(adder.value(), 0);
    // redo: cancel undo, equal to add 5
    memento.redo();
    EXPECT_EQ(adder.value(), 5);
    // redo: cancel undo, equal to add 6
    memento.redo();
    EXPECT_EQ(adder.value(), 11);
    // redo: cancel undo, equal to add 6
    memento.redo();
    EXPECT_EQ(adder.value(), 17);
    // redo: cancel undo, equal to add 6
    memento.redo();
    EXPECT_EQ(adder.value(), 23);
    // redo: all cancel done, nothing to do
    memento.redo();
    EXPECT_EQ(adder.value(), 23);
}
