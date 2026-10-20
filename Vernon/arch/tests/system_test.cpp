#include "arch/ecs/system.h"
#include "arch/ui_system/application.h"
#include <any>
#include <functional>
#include <gtest/gtest.h>
#include <iostream>
#include <memory>
using namespace vernon;

class A {
public:
    A(int a) : _val(a) {}
    void run() { processVal(); }
    virtual void processVal() = 0;
    int &value() { return _val; }
    int value() const { return _val; }
    virtual ~A() = default;

private:
    int _val;
};

class B : public A {
public:
    B(int b) : A(b) {}
    void processVal() override { A::value() += 10; }
};

TEST(SystemTest, SystemGraph) {
    SystemGraph garph;
    int i = 0;
    FunctionSystem *tmp = nullptr;
    auto *sys_a = garph.addSystem<FunctionSystem>(
        [&tmp, &i, &garph]() {
            if (i == 0) {
                tmp = garph.addSystem<FunctionSystem>([]() { std::cout << "update3" << std::endl; },
                                                      SystemExecTag::Update);
                i++;
            }
            std::cout << "update1" << std::endl;
        },
        SystemExecTag::Update);

    auto *sys_b = garph.addSystem<FunctionSystem>(
        [&tmp, &i, &garph]() {
            if (i == 2)
                garph.removeSystem(tmp);
            else {
                i++;
            }
            std::cout << "update2" << std::endl;
        },
        SystemExecTag::Update);
    // dependency a->b
    garph.addDependency(sys_a, sys_b);
    auto *sys_c =
        garph.addSystem<FunctionSystem>([]() { std::cout << "fixed update" << std::endl; }, SystemExecTag::FixedUpdate);
    // dependency a->c
    garph.addDependency(sys_a, sys_c);
    // dependency b->c
    garph.addDependency(sys_b, sys_c);

    int counter = 100000;
    while (counter--) {
        garph.execute();
    }
}

TEST(SystemTest, RemovingAllSystemsDestroysThemWithoutAnotherUpdate) {
    Application app;
    auto state = std::make_shared<int>(0);
    app.addSystem<FunctionSystem>([state]() {}, SystemExecTag::Update);
    app.addSystem<FunctionSystem>([state]() {}, SystemExecTag::FixedUpdate);
    EXPECT_EQ(state.use_count(), 3);

    app.removeAllSystems();
    EXPECT_EQ(state.use_count(), 1);

    int updates = 0;
    app.addSystem<FunctionSystem>([&updates]() { ++updates; }, SystemExecTag::Update);
    app.update();
    EXPECT_EQ(updates, 1);
}

TEST(SystemTest, FixedFrameStepDrivesFrameTimeAndFixedUpdates) {
    SystemGraph graph;
    graph.setFixedFrameStep(Duration{0.25});
    std::vector<double> frame_times;
    int fixed_updates = 0;
    FunctionSystem *system = nullptr;
    system = graph.addSystem<FunctionSystem>([&]() { frame_times.push_back(system->frameTime().count()); },
                                             SystemExecTag::Update);
    system->setCallback([&]() { ++fixed_updates; }, SystemExecTag::FixedUpdate);
    system->changeTickInterval(Duration{0.125});

    for (int frame = 0; frame < 5; ++frame) {
        graph.execute();
    }
    EXPECT_EQ(frame_times, (std::vector<double>{0.0, 0.25, 0.5, 0.75, 1.0}));
    EXPECT_EQ(fixed_updates, 8);

    graph.reset();
    FunctionSystem *restarted = graph.addSystem<FunctionSystem>();
    graph.execute();
    EXPECT_EQ(restarted->frameTime().count(), 0.0);
}