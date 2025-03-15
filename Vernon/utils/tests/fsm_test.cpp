#include "utils/fsm.h"
#include <gtest/gtest.h>
#include <iostream>
#include <string>
using namespace vernon;

enum TestState { State0, State1, State2 };

struct Event0 {
    Event0(int v) { val = v; }
    int val;
};

struct Event1 {
    Event1(double v) { val = v; }
    double val;
};

struct Event2 {
    Event2(const std::string &v) { str = v; }
    std::string str;
};

class FsmTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    FsmTest() : fsm(State0) {
        // You can do set-up work for each test here.
        fsm.transition<Event0>(State0, [](const Event0 &event) { return State0; })
            .transition<Event1>(State0, [](const Event1 &event) { return State1; })
            .transition<Event2>(State0, [](const Event2 &event) { return State2; })
            .transition<Event0>(State1, [](const Event0 &event) { return State0; });
    }

    ~FsmTest() override {
        // You can do clean-up work that doesn't throw exceptions here.
    }

    // If the constructor and destructor are not enough for setting up
    // and cleaning up each test, you can define the following methods:

    void SetUp() override {
        // Code here will be called immediately after the constructor (right
        // before each test).
    }

    void TearDown() override {
        // Code here will be called immediately after each test (right
        // before the destructor).
    }

    // Class members declared here can be used by all tests in the test suite
    // for Foo.
    FiniteStateMachine<TestState> fsm;
};

TEST_F(FsmTest, TransitionValidate) {
    EXPECT_EQ(fsm.currentState(), State0);
    fsm.step(Event0(2));
    EXPECT_EQ(fsm.currentState(), State0);
    fsm.step(Event1(3.5));
    EXPECT_EQ(fsm.currentState(), State1);
    fsm.step(Event0(10));
    EXPECT_EQ(fsm.currentState(), State0);
    fsm.step(Event2("test"));
    EXPECT_EQ(fsm.currentState(), State2);
}
