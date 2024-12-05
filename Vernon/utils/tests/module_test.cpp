#include "utils/module.h"
#include <gtest/gtest.h>

using namespace Vernon;

class ModuleA : public Utils::Module {
public:
    ModuleA(int a) : _val(a) { outputs().emplace("val", Utils::Port("val", &_val, this)); }
    void update() override { _val += 1; }

private:
    int _val;
};

class ModuleB : public Utils::Module {
public:
    ModuleB(int val, const Utils::Port &port) : _val(val), Utils::Module(port) {
        outputs().emplace("out_b", Utils::Port("out_b", &_val, this));
    }
    void update() override { _val = *inputs().begin()->second.get<int>(); }

private:
    int _val;
};

class ModuleGraph {
public:
    template <typename T, typename... Args> Utils::Module::Ports &buildModule(Args &&...args) {
        modules.emplace_back(std::make_unique<T>(std::forward<Args>(args)...));
        return modules.back()->outputs();
    }
    void update() {
        for (auto &module : modules)
            module->update();
    }

private:
    std::vector<std::unique_ptr<Utils::Module>> modules;
};

TEST(ModuleTest, Port) {
    ModuleGraph graph;
    auto &output_a = graph.buildModule<ModuleA>(2);
    auto &output_b = graph.buildModule<ModuleB>(0, output_a["val"]);
    for (int i = 0; i < 100; ++i) {
        graph.update();
        std::cout << *output_b["out_b"].get<int>() << std::endl;
    }
}