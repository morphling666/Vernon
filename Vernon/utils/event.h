#pragma once

#include <any>
#include <functional>
#include <queue>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>

namespace Vernon {
namespace Utils {

class EventBundle {
public:
    /// \brief register event handler for self, if event happen, handler will be called
    template <typename EventType> void addEventHandler(std::function<void(const EventType &)> handler) {
        addEventHandler(std::move(handler), this);
    }
    /// \brief register event handler for target, if event happen, handler will be called
    template <typename EventType>
    void addEventHandler(std::function<void(const EventType &)> handler, EventBundle *target) {
        target_handler[std::type_index(typeid(EventType))][target] =
            [handler = std::move(handler)](const std::any &event) { handler(std::any_cast<const EventType &>(event)); };
    }
    /// \brief emit event, any target registered handler will be called
    template <typename EventType> void emit(const EventType &event) {
        auto tid = std::type_index(typeid(EventType));
        if (target_handler.count(tid)) {
            for (auto &handle : target_handler[tid]) {
                handle.second(event);
            }
        }
    }
    void pushAction(std::function<void()> action) { action_queue.push(std::move(action)); }
    void processAction() {
        while (!action_queue.empty()) {
            action_queue.front()();
            action_queue.pop();
        }
    }
    /// \brief register event for source, when event happen in source, target handler will be called
    template <typename EventType>
    void connect(EventBundle *source, EventBundle *target, std::function<void(const EventType &)> handler) {
        source->addEventHandler(std::move(handler), target);
        sources.insert(source);
    }
    virtual ~EventBundle() {
        for (auto &src : sources) {
            src->removeHandler(this);
        }
    }

protected:
    void removeHandler(EventBundle *target) {
        for (auto &bundle : target_handler) {
            bundle.second.erase(target);
        }
    }
    void removeHandler() { removeHandler(this); }
    std::unordered_map<std::type_index, std::unordered_map<EventBundle *, std::function<void(const std::any &)>>>
        target_handler;
    std::unordered_set<EventBundle *> sources;
    std::queue<std::function<void()>> action_queue;
};

} // namespace Utils
} // namespace Vernon