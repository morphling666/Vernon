#ifndef VERNON_PYTHON_EVENT_H
#define VERNON_PYTHON_EVENT_H

#include <nanobind/nanobind.h>

#include <functional>
#include <queue>
#include <string>
#include <unordered_map>

namespace vernon {

class PyEventBundle {
public:
    PyEventBundle() = default;

    /// \brief register event handler for target, if event happen, handler will be called
    void subscribe(const std::string &event_name, std::function<void(const nanobind::object &)> handler,
                   PyEventBundle *target) {
        target_handler_[event_name][target] = std::move(handler);
    }
    /// \brief publish event, any target registered handler will be called
    void publish(const std::string &event_name, const nanobind::object &event) {
        if (target_handler_.count(event_name)) {
            for (auto &handle : target_handler_[event_name]) {
                handle.second(event);
            }
        }
    }
    void enqueue(std::function<void()> action) { action_queue_.push(std::move(action)); }
    void flush() {
        while (!action_queue_.empty()) {
            action_queue_.front()();
            action_queue_.pop();
        }
    }

    void unsubscribe(const std::string &event_name, PyEventBundle *target) {
        if (target_handler_.count(event_name)) {
            target_handler_[event_name].erase(target);
        }
    }

    ~PyEventBundle() {
        for (auto &bundle : target_handler_) {
            bundle.second.erase(this);
        }
    }

private:
    std::unordered_map<std::string, std::unordered_map<PyEventBundle *, std::function<void(const nanobind::object &)>>>
        target_handler_;
    std::queue<std::function<void()>> action_queue_;
};

} // namespace vernon

#endif
