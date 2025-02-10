#ifndef VERNON_SYSTEM_H
#define VERNON_SYSTEM_H

#include "utils/common.hpp"
#include "utils/graph.h"
#include "utils/module.h"

namespace Vernon {

enum class SystemExecTag { Start, Update, FixedUpdate };
class SystemBase;

struct FixedUpdateEvent {};
struct UpdateEvent {};
struct TickIntervalChange {
    Duration old_tick;
    SystemBase *system{nullptr};
};

class SystemBase : public Utils::Module {
public:
    template <typename... SystemT> SystemBase(SystemT &&...inputs) : Utils::Module(std::forward<SystemT>(inputs)...) {}
    /// \brief fixedupdate interval
    Duration tickInterval() const { return tick_interval; }
    /// \brief change fixedupdate interval
    void changeTickInterval(Duration interval) {
        Duration old_tick = tick_interval;
        tick_interval = interval;
        emit(TickIntervalChange{old_tick, this});
    }
    /// \brief update function will be called with tick_interval
    virtual void fixedUpdate() {}
    /// \brief update function in each frame
    virtual void update() {}

protected:
    Duration tick_interval{20ms};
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

struct TickGroup {
    int updateTickNum(Duration elapsed) {
        int should_tick = (elapsed + last_time_budget) / tick_interval;
        last_time_budget = (elapsed + last_time_budget) - should_tick * tick_interval;
        return should_tick;
    }
    Duration tick_interval;
    std::unordered_set<SystemBase *> system_set;
    // last remain time which is less than interval
    Duration last_time_budget{0ms};
};

class SystemGraph : public Utils::EventBundle {
public:
    SystemGraph() : first_execute(true), need_sort(true) {}
    template <typename T, typename... Args> T *addSystem(Args &&...args) {
        systems.emplace_back(std::make_unique<T>(std::forward<Args>(args)...));
        T *node = dynamic_cast<T *>(systems.back().get());
        ptr_to_pos[node] = systems.size() - 1;
        graph.addNode(node);
        for (auto &input : node->inputs()) {
            auto owner = dynamic_cast<SystemBase *>(input.owner());
            graph.addEdge(owner, node);
        }
        need_sort = true;
        // add to tick group
        addToTickGroup(node);
        // listen system event
        connect<TickIntervalChange>(node, this, [this](const TickIntervalChange &event) {
            // remove from old tick group
            double old_tick = event.old_tick.count();
            tick_groups[old_tick].system_set.erase(event.system);
            // add to new tick group
            addToTickGroup(event.system);
        });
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
                // remove from tick group
                removeFromTickGroup(system);
                systems.pop_back();
                need_sort = true;
            }
        });
    }
    void addDependency(SystemBase *depender, SystemBase *dependee) {
        if (ptr_to_pos.count(depender) && ptr_to_pos.count(dependee)) {
            graph.addEdge(depender, dependee);
            need_sort = true;
        }
    }
    void execute() {
        processAction();
        if (need_sort) {
            topo_sort = graph.topologicalSort();
            need_sort = false;
        }
        TimePoint cur_ts = std::chrono::high_resolution_clock::now();
        if (first_execute) {
            last_ts = cur_ts;
            first_execute = false;
        }
        Duration elapsed = cur_ts - last_ts;

        fixedUpdate(elapsed);
        update();
        // update last timestamp
        last_ts = cur_ts;
    }
    void reset() {
        first_execute = true;
        need_sort = true;
        graph.clear();
        systems.clear();
        ptr_to_pos.clear();
    }

private:
    void addToTickGroup(SystemBase *system) {
        auto interval = system->tickInterval().count();
        tick_groups[interval].tick_interval = system->tickInterval();
        tick_groups[interval].system_set.erase(system);
    }
    void removeFromTickGroup(SystemBase *system) {
        auto interval = system->tickInterval().count();
        tick_groups[interval].system_set.erase(system);
    }
    void fixedUpdate(Duration elapsed) {
        std::unordered_map<double, int> tick_map;
        for (auto &system : topo_sort) {
            auto interval = system->tickInterval().count();
            if (!tick_map.count(interval)) {
                tick_map[interval] = tick_groups[interval].updateTickNum(elapsed);
            }
            int should_tick = tick_map[interval];
            while (should_tick--) {
                system->fixedUpdate();
            }
        }
    }
    void update() {
        for (auto &system : topo_sort) {
            system->update();
        }
    }
    bool first_execute;
    bool need_sort;
    TimePoint cur_ts;
    TimePoint last_ts;
    std::unordered_map<double, TickGroup> tick_groups;
    Utils::DirectedGraph<SystemBase *> graph;
    std::vector<std::unique_ptr<SystemBase>> systems;
    std::unordered_map<SystemBase *, size_t> ptr_to_pos;
    std::vector<SystemBase *> topo_sort;
};

} // namespace Vernon

#endif