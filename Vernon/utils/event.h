#pragma once

#include "macro.h"

#include <any>
#include <functional>
#include <queue>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>

namespace vernon {
namespace utils {

class EventBundle {
public:
    EventBundle() = default;
    DELETE_ALL(EventBundle)

    template <typename EventType> void subscribe(std::function<void(const EventType &)> handler) {
        subscribe(std::move(handler), this);
    }

    template <typename EventType> void subscribe(std::function<void(const EventType &)> handler, EventBundle *sender) {
        auto tid = std::type_index(typeid(EventType));
        sender->reciever_map_[tid].insert(this);
        handler_map_[tid][sender] = [handler = std::move(handler)](const std::any &event) {
            handler(std::any_cast<const EventType &>(event));
        };
    }

    template <typename EventType> void unsubscribe() { unsubscribe<EventType>(this); }

    template <typename EventType> void unsubscribe(EventBundle *sender) {
        auto tid = std::type_index(typeid(EventType));
        if (sender->reciever_map_.count(tid)) {
            sender->reciever_map_[tid].erase(this);
        }
        if (handler_map_.count(tid)) {
            handler_map_[tid].erase(sender);
        }
    }

    void unsubscribeAll(EventBundle *sender) {
        for (auto &[tid, receivers] : sender->reciever_map_) {
            receivers.erase(this);
        }
        for (auto &[tid, senders] : handler_map_) {
            senders.erase(sender);
        }
    }

    /// \brief publish event, any subscribed handler will be called
    /// \param defer if true, handlers are queued and executed on receiver's next flush()
    template <typename EventType> void publish(const EventType &event, bool defer = false) {
        auto tid = std::type_index(typeid(EventType));
        auto iter = reciever_map_.find(tid);
        if (iter == reciever_map_.end()) {
            return;
        }

        // Copy receiver set — a handler may subscribe/unsubscribe during iteration
        auto receivers = iter->second;
        for (auto *recv : receivers) {
            auto hit = recv->handler_map_.find(tid);
            if (hit == recv->handler_map_.end()) {
                continue;
            }
            auto sit = hit->second.find(this);
            if (sit == hit->second.end()) {
                continue;
            }
            if (defer) {
                recv->enqueue([handler = sit->second, evt = std::any(event)]() { handler(evt); });
            } else {
                sit->second(event);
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

    template <typename EventType>
    static void connect(EventBundle *sender, EventBundle *reciever, std::function<void(const EventType &)> handler) {
        reciever->subscribe(std::move(handler), sender);
    }

    template <typename EventType> static void disconnect(EventBundle *sender, EventBundle *reciever) {
        reciever->unsubscribe<EventType>(sender);
    }

    virtual ~EventBundle() {
        // Clean up as receiver: remove this from all senders' receiver maps
        for (auto &[tid, senders] : handler_map_) {
            for (auto &[sender, handler] : senders) {
                if (sender != this) {
                    sender->reciever_map_[tid].erase(this);
                }
            }
        }
        handler_map_.clear();

        // Clean up as sender: remove this from all receivers' handler maps
        for (auto &[tid, receivers] : reciever_map_) {
            for (auto *recv : receivers) {
                if (recv != this) {
                    recv->handler_map_[tid].erase(this);
                }
            }
        }
        reciever_map_.clear();
    }

private:
    // Sender side: {event_type → set of receivers}
    std::unordered_map<std::type_index, std::unordered_set<EventBundle *>> reciever_map_;
    // Receiver side: {event_type → {sender → handler}}
    std::unordered_map<std::type_index, std::unordered_map<EventBundle *, std::function<void(const std::any &)>>>
        handler_map_;
    std::queue<std::function<void()>> action_queue_;
};

} // namespace utils
} // namespace vernon
