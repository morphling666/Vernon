#include "utils/module.h"
#include <gtest/gtest.h>

using namespace Vernon;

class UpdateModule : public Utils::Module {
public:
    template <typename... PortT> UpdateModule(PortT &&...ports) : Utils::Module(std::forward<PortT>(ports)...) {}
    virtual void update() {}
};
class ModuleA : public UpdateModule {
public:
    ModuleA(int a) : _val(a) { addOutPort(Utils::Port("out_a", &_val, this)); }
    const Utils::Port &valPort() const { return *outputs().begin(); }
    void update() override { _val += 1; }
    int value() const { return _val; }

private:
    int _val;
};

class ModuleB : public UpdateModule {
public:
    ModuleB(int val, const Utils::Port &port) : UpdateModule(port), _val(*port.get<int>() + val) {
        addOutPort(Utils::Port("out_b", &_val, this));
    }
    const Utils::Port &valPort() const { return *outputs().begin(); }
    void update() override { _val += *(inputs().begin()->get<int>()); }
    int value() const { return _val; }

private:
    int _val;
};

class ModuleGraph {
public:
    template <typename T, typename... Args> T *buildModule(Args &&...args) {
        modules.emplace_back(std::make_unique<T>(std::forward<Args>(args)...));
        T *module = dynamic_cast<T *>(modules.back().get());
        return module;
    }
    void update() {
        for (auto &module : modules)
            module->update();
    }

private:
    std::vector<std::unique_ptr<UpdateModule>> modules;
};

TEST(ModuleTest, Port) {
    ModuleGraph graph;
    auto module_a = graph.buildModule<ModuleA>(2);
    auto module_b = graph.buildModule<ModuleB>(2, module_a->valPort());
    for (int i = 0; i < 100; ++i) {
        graph.update();
        std::cout << module_b->value() << std::endl;
    }
}