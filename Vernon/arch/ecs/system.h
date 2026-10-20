#ifndef VERNON_SYSTEM_H
#define VERNON_SYSTEM_H

#include "utils/common.hpp"
#include "utils/graph.h"
#include "utils/module.h"
#include "utils/option.hpp"

namespace vernon {

enum class SystemExecTag { Start, Update, FixedUpdate };
class SystemBase;
class SystemGraph;

struct FixedUpdateEvent {};
struct UpdateEvent {};
struct TickIntervalChange {
    Duration old_tick;
    SystemBase *system{nullptr};
};

class SystemBase : public utils::Module {
public:
    template <typename... SystemT> SystemBase(SystemT &&...inputs) : utils::Module(std::forward<SystemT>(inputs)...) {}
    /// \brief fixedupdate interval
    Duration tickInterval() const { return tick_interval; }
    /// \brief change fixedupdate interval
    void changeTickInterval(Duration interval) {
        Duration old_tick = tick_interval;
        tick_interval = interval;
        publish(TickIntervalChange{old_tick, this});
    }
    /// \brief update function will be called with tick_interval
    virtual void fixedUpdate() {}
    /// \brief update function in each frame
    virtual void update() {}
    /// \brief time of the current frame since the owning graph's first frame; time-dependent systems read it instead
    /// of the wall clock so that a fixed frame step makes them deterministic
    Duration frameTime() const { return frame_time_ != nullptr ? *frame_time_ : Duration{0}; }

protected:
    Duration tick_interval{20ms};

private:
    friend class SystemGraph;
    const Duration *frame_time_{nullptr};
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

class SystemGraph : public utils::EventBundle {
public:
    SystemGraph() : first_execute(true), need_sort(true) {}
    // Systems point at frame_time, so the graph must stay where it was constructed.
    SystemGraph(const SystemGraph &) = delete;
    SystemGraph &operator=(const SystemGraph &) = delete;
    template <typename T, typename... Args> T *addSystem(Args &&...args) {
        systems.emplace_back(std::make_unique<T>(std::forward<Args>(args)...));
        T *node = dynamic_cast<T *>(systems.back().get());
        node->frame_time_ = &frame_time;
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
        enqueue([system, this]() {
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
        flushAll();
        if (need_sort) {
            topo_sort = graph.topologicalSort();
            need_sort = false;
        }
        TimePoint cur_ts = std::chrono::high_resolution_clock::now();
        Duration elapsed{0};
        if (!first_execute) {
            elapsed = fixed_frame_step ? *fixed_frame_step : cur_ts - last_ts;
        }
        first_execute = false;
        last_ts = cur_ts;
        frame_time += elapsed;

        fixedUpdate(elapsed);
        update();
    }
    /// \brief advance every frame by `step` instead of the wall-clock time since the previous frame; `none` restores
    /// the wall clock
    void setFixedFrameStep(Option<Duration> step) { fixed_frame_step = step; }
    /// \brief destroy every system now, and restart the frame time
    void reset() {
        // Pending removals must not outlive the systems: a later system allocated at a freed address would match one.
        flushAll();
        first_execute = true;
        frame_time = Duration{0};
        need_sort = true;
        graph.clear();
        topo_sort.clear();
        tick_groups.clear();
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
    TimePoint last_ts;
    Duration frame_time{0};
    Option<Duration> fixed_frame_step;
    std::unordered_map<double, TickGroup> tick_groups;
    utils::DirectedGraph<SystemBase *> graph;
    std::vector<std::unique_ptr<SystemBase>> systems;
    std::unordered_map<SystemBase *, size_t> ptr_to_pos;
    std::vector<SystemBase *> topo_sort;
};

} // namespace vernon

#endif