#ifndef VERNON_WORLD_EVENT_H
#define VERNON_WORLD_EVENT_H

#include "utils/result.hpp"
#include "utils/types.h"
#include "world/type.h"

#include <algorithm>
#include <deque>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace vernon::world {

/// Declares the events of `T`, things that happen rather than facts: `Writes<Events<T>>` publishes them and
/// `Reads<const Events<T>>` reads them through an `EventCursor<T>`. Any number of systems publish one type of events.
template <typename T> struct Events {
    using Event = T;
};

/// The name events of `T` are declared and kept under, apart from the names of components.
template <typename T> std::string eventName() { return "events:" + typeName<T>(); }

/// The events of one name, kept from their emission until every cursor open over them has read them; with no cursor
/// open they are dropped as published. A cursor sees the events published after it opened.
class EventQueueBase {
public:
    virtual ~EventQueueBase() = default;
    EventQueueBase() = default;
    EventQueueBase(const EventQueueBase &) = delete;
    EventQueueBase &operator=(const EventQueueBase &) = delete;

    u32 openCursor() {
        const auto free = std::find(cursor_reads_.begin(), cursor_reads_.end(), closed);
        if (free != cursor_reads_.end()) {
            *free = end_;
            return static_cast<u32>(free - cursor_reads_.begin());
        }
        cursor_reads_.push_back(end_);
        return static_cast<u32>(cursor_reads_.size() - 1);
    }
    void closeCursor(u32 slot) {
        cursor_reads_[slot] = closed;
        trim();
    }

    Result<Unit, std::string> validate(const std::string &name) const {
        if (kept() != end_ - first_) {
            return Err(name + " keeps events it does not count");
        }
        bool open = false;
        for (const u64 read : cursor_reads_) {
            if (read == closed) {
                continue;
            }
            open = true;
            if (read < first_ || read > end_) {
                return Err(name + " has a cursor outside the events it keeps");
            }
        }
        if (!open && kept() != 0) {
            return Err(name + " keeps events no cursor reads");
        }
        return Ok(unit);
    }

protected:
    static constexpr u64 closed = std::numeric_limits<u64>::max();

    bool anyOpen() const {
        return std::any_of(cursor_reads_.begin(), cursor_reads_.end(), [](u64 read) { return read != closed; });
    }
    /// Drops the events every open cursor has read.
    void trim() {
        u64 oldest = end_;
        for (const u64 read : cursor_reads_) {
            oldest = std::min(oldest, read);
        }
        dropFront(static_cast<usize>(oldest - first_));
        first_ = oldest;
    }

    virtual usize kept() const = 0;
    virtual void dropFront(usize count) = 0;

    // The sequence numbers of the oldest event kept and of the next one published.
    u64 first_{0};
    u64 end_{0};
    // The sequence each cursor reads next, or `closed` for a free slot.
    std::vector<u64> cursor_reads_;
};

template <typename T> class EventQueue final : public EventQueueBase {
public:
    void push(T event) {
        if (anyOpen()) {
            events_.push_back(std::move(event));
            ++end_;
        } else {
            ++first_;
            ++end_;
        }
    }

    /// Visits, as `visit(const T &)`, the events published since the cursor in `slot` last read, in the order
    /// published; events `visit` publishes come in the next read. `visit` must not close the cursor. Returns how many
    /// it visited.
    template <typename F> usize read(u32 slot, F &&visit) {
        const u64 from = cursor_reads_[slot];
        const u64 to = end_;
        // By index from `first_` each time: a deque's push keeps references but not iterators.
        for (u64 at = from; at < to; ++at) {
            visit(static_cast<const T &>(events_[static_cast<usize>(at - first_)]));
        }
        cursor_reads_[slot] = to;
        trim();
        return static_cast<usize>(to - from);
    }

private:
    usize kept() const override { return events_.size(); }
    void dropFront(usize count) override { events_.erase(events_.begin(), events_.begin() + count); }

    std::deque<T> events_;
};

/// Follows the events of `T`; see `World::events`. The world must outlive it.
template <typename T> class EventCursor {
public:
    EventCursor(EventCursor &&other) noexcept : queue_(std::exchange(other.queue_, nullptr)), slot_(other.slot_) {}
    EventCursor &operator=(EventCursor &&other) noexcept {
        if (this != &other) {
            close();
            queue_ = std::exchange(other.queue_, nullptr);
            slot_ = other.slot_;
        }
        return *this;
    }
    EventCursor(const EventCursor &) = delete;
    EventCursor &operator=(const EventCursor &) = delete;
    ~EventCursor() { close(); }

private:
    friend class World;
    EventCursor(EventQueue<T> *queue, u32 slot) : queue_(queue), slot_(slot) {}
    void close() {
        if (queue_ != nullptr) {
            queue_->closeCursor(slot_);
        }
    }

    EventQueue<T> *queue_;
    u32 slot_;
};

} // namespace vernon::world

#endif
