#pragma once

#include "macro.h"
#include "types.h"

#include <any>
#include <functional>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {
namespace utils {

/// Per-subscriber dispatch mode, chosen at subscribe/connect time.
/// - Immediate: handler fires synchronously during publish (default).
/// - Queue:     handler is deferred, no dedup. Each publish enqueues.
/// - Coalesce:  handler is deferred with per-{type, sender} dedup.
///              Duplicate publishes from the same sender are skipped.
enum class DeferMode : u8 { Immediate = 0, Queue = 1, Coalesce = 2 };

class EventBundle {
public:
    EventBundle() = default;
    DELETE_ALL(EventBundle)

    template <typename EventType>
    void subscribe(std::function<void(const EventType &)> handler, DeferMode mode = DeferMode::Immediate) {
        subscribe(std::move(handler), this, mode);
    }

    template <typename EventType>
    void subscribe(std::function<void(const EventType &)> handler, EventBundle *sender,
                   DeferMode mode = DeferMode::Immediate) {
        auto tid = std::type_index(typeid(EventType));
        sender->slots_[tid].receivers.insert(this);
        slots_[tid].handlers[sender] = {
            [handler = std::move(handler)](const std::any &event) { handler(std::any_cast<const EventType &>(event)); },
            mode};
    }

    template <typename EventType> void unsubscribe() { unsubscribe<EventType>(this); }

    template <typename EventType> void unsubscribe(EventBundle *sender) {
        auto tid = std::type_index(typeid(EventType));
        auto sit = sender->slots_.find(tid);
        if (sit != sender->slots_.end()) {
            sit->second.receivers.erase(this);
        }
        auto it = slots_.find(tid);
        if (it != slots_.end()) {
            it->second.handlers.erase(sender);
        }
    }

    void unsubscribeAll(EventBundle *sender) {
        for (auto &[tid, slot] : sender->slots_) {
            slot.receivers.erase(this);
        }
        for (auto &[tid, slot] : slots_) {
            slot.handlers.erase(sender);
        }
    }

    /// Publish an event. Each receiver's handler fires according to the
    /// DeferMode chosen at subscribe time (Immediate / Queue / Coalesce).
    template <typename EventType> void publish(const EventType &event) {
        auto tid = std::type_index(typeid(EventType));
        auto iter = slots_.find(tid);
        if (iter == slots_.end()) {
            return;
        }

        // Copy receiver set — a handler may subscribe/unsubscribe during iteration
        auto receivers = iter->second.receivers;
        for (auto *recv : receivers) {
            auto &recv_slot = recv->slots_[tid];
            auto sit = recv_slot.handlers.find(this);
            if (sit == recv_slot.handlers.end()) {
                continue;
            }

            auto &entry = sit->second;
            switch (entry.mode) {
            case DeferMode::Immediate:
                entry.fn(event);
                break;

            case DeferMode::Queue:
                recv_slot.deferred.push_back([fn = entry.fn, evt = std::any(event)]() { fn(evt); });
                break;

            case DeferMode::Coalesce:
                if (recv_slot.pending_senders.insert(this).second) {
                    recv_slot.deferred.push_back([fn = entry.fn, evt = std::any(event)]() { fn(evt); });
                }
                break;
            }
        }
    }

    /// Enqueue a free-standing action (no event type) for the next flushAll().
    void enqueue(std::function<void()> action) {
        slots_[std::type_index(typeid(void))].deferred.push_back(std::move(action));
    }

    /// Flush deferred events of a specific type (both Queue and Coalesce).
    template <typename EventType> void flush() {
        auto tid = std::type_index(typeid(EventType));
        auto it = slots_.find(tid);
        if (it != slots_.end()) {
            for (auto &action : it->second.deferred)
                action();
            it->second.deferred.clear();
            it->second.pending_senders.clear();
        }
    }

    /// Flush all deferred events of all types.
    void flushAll() {
        for (auto &[tid, slot] : slots_) {
            for (auto &action : slot.deferred)
                action();
            slot.deferred.clear();
            slot.pending_senders.clear();
        }
    }

    template <typename EventType>
    static void connect(EventBundle *sender, EventBundle *reciever, std::function<void(const EventType &)> handler,
                        DeferMode mode = DeferMode::Immediate) {
        reciever->subscribe(std::move(handler), sender, mode);
    }

    template <typename EventType> static void disconnect(EventBundle *sender, EventBundle *reciever) {
        reciever->unsubscribe<EventType>(sender);
    }

    virtual ~EventBundle() {
        for (auto &[tid, slot] : slots_) {
            slot.deferred.clear();
            slot.pending_senders.clear();
        }

        // Clean up as receiver: remove this from all senders' receiver sets
        for (auto &[tid, slot] : slots_) {
            for (auto &[sender, entry] : slot.handlers) {
                if (sender != this) {
                    auto sit = sender->slots_.find(tid);
                    if (sit != sender->slots_.end()) {
                        sit->second.receivers.erase(this);
                    }
                }
            }
        }

        // Clean up as sender: remove this from all receivers' handler maps
        for (auto &[tid, slot] : slots_) {
            for (auto *recv : slot.receivers) {
                if (recv != this) {
                    auto rit = recv->slots_.find(tid);
                    if (rit != recv->slots_.end()) {
                        rit->second.handlers.erase(this);
                        rit->second.pending_senders.erase(this);
                    }
                }
            }
        }

        slots_.clear();
    }

private:
    /// Per-event-type bookkeeping, shared by subscribe/publish/flush.
    ///
    ///   Sender A  ──publish(Evt)──►  Receiver B
    ///
    ///   A.slots_[Evt].receivers  contains B              (sender knows who listens)
    ///   B.slots_[Evt].handlers   contains {A→{fn,mode}}  (receiver knows how to handle)
    ///
    /// The DeferMode lives on the receiver side (per subscription). publish()
    /// checks each receiver's mode and dispatches accordingly: Immediate fires
    /// inline, Queue/Coalesce append to the receiver's deferred vector.
    struct HandlerEntry {
        std::function<void(const std::any &)> fn;
        DeferMode mode{DeferMode::Immediate};
    };
    struct EventSlot {
        /// Who is listening — lives on the *sender* side.
        std::unordered_set<EventBundle *> receivers;

        /// How to handle — lives on the *receiver* side.
        /// Maps sender → {handler function, defer mode}.
        std::unordered_map<EventBundle *, HandlerEntry> handlers;

        /// Pending actions from Queue / Coalesce, drained by flush.
        std::vector<std::function<void()>> deferred;

        /// Coalesce dedup set — if sender is already present, publish is skipped.
        std::unordered_set<EventBundle *> pending_senders;
    };
    std::unordered_map<std::type_index, EventSlot> slots_;
};

} // namespace utils
} // namespace vernon
