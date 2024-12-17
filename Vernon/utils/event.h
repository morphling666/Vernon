#pragma once

#include "macro.h"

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
    EventBundle() = default;
    // delete copy and move constructor
    DELETE_ALL(EventBundle)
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
    static void connect(EventBundle *sender, EventBundle *reciever, std::function<void(const EventType &)> handler) {
        sender->addEventHandler(std::move(handler), reciever);
    }
    /// \brief register event for source, when event happen in source, target handler will be called
    template <typename EventType>
    static void disconnect(EventBundle *sender, EventBundle *reciever) {
        auto tid = std::type_index(typeid(EventType));
        sender->target_handler[tid].erase(reciever);
    }
    
    virtual ~EventBundle() = default;

protected:
    void removeHandler(EventBundle *target) {
        for (auto &bundle : target_handler) {
            bundle.second.erase(target);
        }
    }
    void removeHandler() { removeHandler(this); }
    std::unordered_map<std::type_index, std::unordered_map<EventBundle *, std::function<void(const std::any &)>>>
        target_handler;
    std::queue<std::function<void()>> action_queue;
};

} // namespace Utils
} // namespace Vernon