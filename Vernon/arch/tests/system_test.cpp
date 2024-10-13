#include "utils/fsm.h"
#include <any>
#include <chrono>
#include <functional>
#include <gtest/gtest.h>
#include <iostream>
#include <memory>
using namespace std::chrono_literals;
using namespace Vernon;
enum class SystemExecTag { Start, Update, FixedUpdate, PostUpdate };

class System {
public:
    template <typename F> System(F &&func, SystemExecTag tag) { callbacks[tag] = std::forward<F>(func); }
    virtual void update() {
        auto it = callbacks.find(SystemExecTag::Update);
        if (it != callbacks.end()) {
            it->second();
        }
    }
    virtual void fixedUpdate() {
        auto it = callbacks.find(SystemExecTag::FixedUpdate);
        if (it != callbacks.end()) {
            it->second();
        }
    }
    virtual void postUpdate() {
        auto it = callbacks.find(SystemExecTag::PostUpdate);
        if (it != callbacks.end()) {
            it->second();
        }
    }

protected:
    std::unordered_map<SystemExecTag, std::function<void()>, EnumClassHash> callbacks;
    std::any input_port;
    std::any output_port;
};

class UISystem : public System {
public:
    void fixedUpdate() override {}
    void update() override {
        std::cout << "ui update" << std::endl;
        // imgui render
    }
};

class PresentSystem : public System {
public:
    void fixedUpdate() override {}
    void update() override { std::cout << "present update" << std::endl; }
};

// UI System -> PhysicsSystem -> Gameplay -> PresentSystem

class SystemManager {
    friend class System;

public:
    SystemManager() : first_execute(true), ticked(0) {}
    template <typename T, typename... Args> T *addSystem(Args &&...args) {
        systems.emplace_back(std::make_unique<T>(std::forward<Args>(args)...));
        return systems.back().get();
    }
    void execute() {
        cur_ts = std::chrono::high_resolution_clock::now();
        if (first_execute) {
            start_ts = cur_ts;
            first_execute = false;
        }
        auto elapsed = cur_ts - start_ts;
        int should_ticked = elapsed / 20ms;
        std::cout << "elapsed=" << elapsed.count() << ",should_tick=" << should_ticked << ",current_tick=" << ticked
                  << std::endl;
        while (ticked < should_ticked) {
            fixedUpdate();
            ++ticked;
        }
        update();
    }

protected:
    void fixedUpdate() {
        for (auto &system : systems) {
            system->fixedUpdate();
        }
    }
    void update() {
        for (auto &system : systems) {
            system->update();
        }
    }
    bool first_execute;
    int ticked;
    std::chrono::time_point<std::chrono::high_resolution_clock> cur_ts;
    std::chrono::time_point<std::chrono::high_resolution_clock> start_ts;
    std::vector<std::unique_ptr<System>> systems;
};

TEST(SystemTest, SystemGraph) {
    SystemManager manager;
    manager.addSystem<System>([]() { std::cout << "update1" << std::endl; }, SystemExecTag::Update);
    manager.addSystem<System>([]() { std::cout << "update2" << std::endl; }, SystemExecTag::Update);
    manager.addSystem<System>([]() { std::cout << "fixed update" << std::endl; }, SystemExecTag::FixedUpdate);
    manager.execute();
}