#ifndef VERNON_SYSTEM_H
#define VERNON_SYSTEM_H

#include "utils/event.h"
#include "utils/fsm.h"
#include "utils/graph.h"

#include <chrono>
using namespace std::chrono_literals;

namespace Vernon {

enum class SystemExecTag { Start, Update, FixedUpdate };
using Duration = std::chrono::duration<double>;
using TimePoint = std::chrono::time_point<std::chrono::high_resolution_clock>;
struct FixedUpdateEvent {};
struct UpdateEvent {};

class SystemBase : public Utils::EventBundle {
public:
    template <typename... SystemT> SystemBase(SystemT &&...inputs) {
        static_assert((std::is_base_of_v<SystemBase, std::remove_pointer_t<std::decay_t<SystemT>>> && ...),
                      "All types must derive from SystemBase");
        (_inputs.emplace_back(std::forward<SystemT>(inputs)), ...);
    }
    virtual void fixedUpdate() = 0;
    virtual void update() = 0;
    const std::vector<SystemBase *> &inputs() const { return _inputs; }
    virtual ~SystemBase() = default;

protected:
    std::vector<SystemBase *> _inputs;
};

class FunctionSystem : public SystemBase {
public:
    using SystemBase::SystemBase;
    template <typename Func, typename... SystemT>
    FunctionSystem(Func &&func, SystemExecTag tag, SystemT &&...inputs) : SystemBase(std::forward<SystemT>(inputs)...) {
        setCallback(std::forward<Func>(func), tag);
    }
    template <typename Func> void setCallback(Func &&func, SystemExecTag tag) {
        switch (tag) {
        case SystemExecTag::Update:
            update_callback = std::forward<Func>(func);
            break;
        case SystemExecTag::FixedUpdate:
            fixedupdate_callback = std::forward<Func>(func);
            break;
        default:
            break;
        }
    }
    void fixedUpdate() override {
        if (fixedupdate_callback)
            fixedupdate_callback();
    }
    void update() override {
        if (update_callback)
            update_callback();
    }

private:
    std::function<void()> fixedupdate_callback;
    std::function<void()> update_callback;
};

class SystemGraph : public Utils::EventBundle {
public:
    using SystemId = int;
    SystemGraph() : global_id(0), first_execute(true), need_sort(true), ticked(0) {}
    template <typename T, typename... Args> T *addSystem(Args &&...args) {
        systems.emplace_back(std::make_unique<T>(std::forward<Args>(args)...));
        T *node = dynamic_cast<T *>(systems.back().get());
        ptr_to_pos[node] = systems.size() - 1;
        graph.addNode(node);
        for (auto &input : node->inputs()) {
            graph.addEdge(input, node);
        }
        need_sort = true;
        return node;
    }
    void removeSystem(SystemBase *system) {
        pushAction([&, this]() {
            auto it = ptr_to_pos.find(system);
            if (it != ptr_to_pos.end()) {
                size_t offset = it->second;
                ptr_to_pos.erase(system);
                if (offset != systems.size() - 1) {
                    ptr_to_pos[systems.back().get()] = offset;
                    std::swap(systems[offset], systems.back());
                }
                graph.deleteNode(system);
                systems.pop_back();
                need_sort = true;
            }
        });
    }
    void execute() {
        processAction();
        if (need_sort) {
            topo_sort = graph.topologicalSort();
            need_sort = false;
        }
        TimePoint cur_ts = std::chrono::high_resolution_clock::now();
        if (first_execute) {
            start_ts = cur_ts;
            first_execute = false;
        }
        elapsed = cur_ts - start_ts;
        int should_ticked = elapsed / 20ms;
        std::cout << "elapsed=" << elapsed.count() << ",should_tick=" << should_ticked << ",current_tick=" << ticked
                  << std::endl;
        while (ticked < should_ticked) {
            fixedUpdate();
            ++ticked;
        }
        update();
    }
    void reset() {
        first_execute = true;
        global_id = 0;
        graph.clear();
        systems.clear();
    }

private:
    void fixedUpdate() {
        for (auto &system : topo_sort) {
            system->fixedUpdate();
        }
    }
    void update() {
        for (auto &system : topo_sort) {
            system->update();
        }
    }
    bool first_execute;
    bool need_sort;
    int ticked;
    SystemId global_id;
    TimePoint start_ts;
    Duration elapsed;
    Utils::DirectedGraph<SystemBase *> graph;
    std::vector<std::unique_ptr<SystemBase>> systems;
    std::unordered_map<SystemBase *, size_t> ptr_to_pos;
    std::vector<SystemBase *> topo_sort;
};

} // namespace Vernon

#endif