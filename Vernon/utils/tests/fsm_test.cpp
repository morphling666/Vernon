#include "utils/fsm.h"
#include <gtest/gtest.h>
#include <iostream>
#include <string>
using namespace Vernon;

enum TestState { State0, State1, State2 };

struct Event0 : public Event {
    Event0() { encoding = 1; }
    Event0(int v) : Event0() { val = v; }
    int val;
};

struct Event1 : public Event {
    Event1() { encoding = 2; }
    Event1(double v) : Event1() { val = v; }
    double val;
};

struct Event2 : public Event {
    Event2() { encoding = 3; }
    Event2(const std::string &v) : Event2() { str = v; }
    std::string str;
};

TEST(FsmTest, FunctionalValidate) {
    FiniteStateMachine<TestState> fsm(State0);
    fsm.transition<Event0>(State0,
                           [](const Event0 &event) {
                               std::cout << "0=" << event.val << std::endl;
                               return State0;
                           })
        .transition<Event1>(State0,
                            [](const Event1 &event) {
                                std::cout << "1=" << event.val << std::endl;
                                return State1;
                            })
        .transition<Event2>(State0,
                            [](const Event2 &event) {
                                std::cout << "2=" << event.str << std::endl;
                                return State2;
                            })
        .transition<Event0>(State1, [](const Event0 &event) {
            std::cout << "3=" << event.val << std::endl;
            return State0;
        });
    fsm.step(Event0(2));
    fsm.step(Event1(3.5));
    fsm.step(Event0(10));
    fsm.step(Event2("test"));
}

int main() {
    FiniteStateMachine<TestState> fsm(State0);
    fsm.transition<Event0>(State0,
                           [](const Event0 &event) {
                               std::cout << "0=" << event.val << std::endl;
                               return State0;
                           })
        .transition<Event1>(State0,
                            [](const Event1 &event) {
                                std::cout << "1=" << event.val << std::endl;
                                return State1;
                            })
        .transition<Event2>(State0,
                            [](const Event2 &event) {
                                std::cout << "2=" << event.str << std::endl;
                                return State2;
                            })
        .transition<Event0>(State1, [](const Event0 &event) {
            std::cout << "3=" << event.val << std::endl;
            return State0;
        });
    fsm.step(Event0(2));
    fsm.step(Event1(3.5));
    fsm.step(Event0(10));
    fsm.step(Event2("test"));
    return 0;
}
