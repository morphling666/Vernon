#ifndef VERNON_RENDER_GENERATIONAL_TABLE_H
#define VERNON_RENDER_GENERATIONAL_TABLE_H

#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <algorithm>
#include <functional>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace vernon::render {

/// Generational reference to a row of an Engine table. Generation 0 never names a live row.
template <typename Tag> struct TableHandle {
    u32 index{std::numeric_limits<u32>::max()};
    u32 generation{0};

    bool valid() const { return generation != 0; }
    friend bool operator==(TableHandle left, TableHandle right) {
        return left.index == right.index && left.generation == right.generation;
    }
    friend bool operator!=(TableHandle left, TableHandle right) { return !(left == right); }
};

/// Dense rows behind generational handles. Every add and replace stamps the row with a revision unique over the
/// table's lifetime, so a mirror keyed by slot detects both content changes and slot reuse by comparing revisions.
template <typename Tag, typename T> class GenerationalTable {
public:
    using Handle = TableHandle<Tag>;

    struct Row {
        Handle handle;
        u64 revision{};
        T value;
    };

    Result<Handle, std::string> add(T value) {
        if (free_head_ == npos && slots_.size() >= npos) {
            return Err("Table slot space is exhausted");
        }
        u32 slot = free_head_;
        if (slot != npos) {
            free_head_ = slots_[slot].next_free;
            slots_[slot].next_free = npos;
        } else {
            slot = static_cast<u32>(slots_.size());
            slots_.emplace_back();
        }
        const Handle handle{slot, slots_[slot].generation};
        slots_[slot].dense = static_cast<u32>(rows_.size());
        rows_.push_back({handle, next_revision_++, std::move(value)});
        return Ok(handle);
    }

    Result<Unit, std::string> replace(Handle handle, T value) {
        if (!contains(handle)) {
            return Err("Table handle is stale or invalid");
        }
        Row &row = rows_[slots_[handle.index].dense];
        row.value = std::move(value);
        row.revision = next_revision_++;
        return Ok(unit);
    }

    /// Replaces the value but keeps the revision, for a table whose rows count their own in-place updates.
    Result<Unit, std::string> overwrite(Handle handle, T value) {
        if (!contains(handle)) {
            return Err("Table handle is stale or invalid");
        }
        rows_[slots_[handle.index].dense].value = std::move(value);
        return Ok(unit);
    }

    Result<Unit, std::string> remove(Handle handle) {
        if (!contains(handle)) {
            return Err("Table handle is stale or invalid");
        }
        Slot &slot = slots_[handle.index];
        const u32 dense = slot.dense;
        if (dense + 1 != rows_.size()) {
            rows_[dense] = std::move(rows_.back());
            slots_[rows_[dense].handle.index].dense = dense;
        }
        rows_.pop_back();
        slot.dense = npos;
        // A slot whose generation would wrap is retired, so no stale handle can ever match a later row.
        if (slot.generation != npos) {
            ++slot.generation;
            slot.next_free = free_head_;
            free_head_ = handle.index;
        }
        return Ok(unit);
    }

    bool contains(Handle handle) const {
        return handle.valid() && handle.index < slots_.size() && slots_[handle.index].dense != npos &&
               slots_[handle.index].generation == handle.generation;
    }

    ConstOptionRef<Row> find(Handle handle) const {
        if (!contains(handle)) {
            return none;
        }
        return std::cref(rows_[slots_[handle.index].dense]);
    }

    const std::vector<Row> &rows() const { return rows_; }
    usize size() const { return rows_.size(); }
    /// Number of slot rows a mirror table needs.
    usize slotCapacity() const { return slots_.size(); }

    Result<Unit, std::string> validate() const {
        usize free_count = 0;
        for (u32 slot = free_head_; slot != npos; slot = slots_[slot].next_free) {
            if (slot >= slots_.size() || ++free_count > slots_.size()) {
                return Err("Table free list is corrupt");
            }
            if (slots_[slot].dense != npos || slots_[slot].generation == npos) {
                return Err("Table free list holds a live or retired slot");
            }
        }
        usize dead_slots = 0;
        usize retired_slots = 0;
        for (const Slot &slot : slots_) {
            if (slot.generation == 0) {
                return Err("Table slot has generation 0");
            }
            if (slot.dense == npos) {
                ++dead_slots;
                retired_slots += slot.generation == npos ? 1U : 0U;
            } else if (slot.dense >= rows_.size()) {
                return Err("Table slot points past the dense rows");
            }
        }
        if (dead_slots != free_count + retired_slots || rows_.size() + dead_slots != slots_.size()) {
            return Err("Table slot accounting is inconsistent");
        }
        std::vector<u64> revisions;
        revisions.reserve(rows_.size());
        for (usize dense = 0; dense < rows_.size(); ++dense) {
            const Handle handle = rows_[dense].handle;
            if (handle.index >= slots_.size() || slots_[handle.index].dense != dense ||
                slots_[handle.index].generation != handle.generation) {
                return Err("Table handle does not round-trip through its slot");
            }
            if (rows_[dense].revision >= next_revision_) {
                return Err("Table row revision was never issued");
            }
            revisions.push_back(rows_[dense].revision);
        }
        std::sort(revisions.begin(), revisions.end());
        if (std::adjacent_find(revisions.begin(), revisions.end()) != revisions.end()) {
            return Err("Table rows share a revision");
        }
        return Ok(unit);
    }

private:
    static constexpr u32 npos = std::numeric_limits<u32>::max();

    struct Slot {
        u32 generation{1};
        u32 dense{npos};
        u32 next_free{npos};
    };

    std::vector<Row> rows_;
    std::vector<Slot> slots_;
    u32 free_head_{npos};
    u64 next_revision_{1};
};

} // namespace vernon::render

#endif
