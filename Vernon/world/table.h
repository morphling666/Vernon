#ifndef VERNON_WORLD_TABLE_H
#define VERNON_WORLD_TABLE_H

#include "utils/format.hpp"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"
#include "world/entity.h"
#include "world/type.h"

#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon::world {

class World;

/// What destroying a relation's target does to the entities relating to it: `Cascade` destroys them, `Unlink` removes
/// their relation, and `Detach` calls the relation's `void detach(const World &, Entity self)`, which must null its
/// target and may rewrite its other fields from the world as it was before the destroy.
enum class RelationPolicy : u8 { Cascade, Unlink, Detach };

namespace detail {

template <typename T, typename = void> struct IsRelation : std::false_type {};
template <typename T>
struct IsRelation<T, std::void_t<decltype(std::declval<const T &>().target())>>
    : std::is_same<decltype(std::declval<const T &>().target()), Entity> {};

template <typename T, typename = void> struct HasDetach : std::false_type {};
template <typename T>
struct HasDetach<T, std::void_t<decltype(std::declval<T &>().detach(std::declval<const World &>(), Entity{}))>>
    : std::true_type {};

} // namespace detail

/// A relation is a component whose `target()` names another entity, or no entity while it is unlinked, with static
/// `policy` and `acyclic` members.
template <typename T> inline constexpr bool is_relation_v = detail::IsRelation<T>::value;

/// The rows of one type that changed since a cursor last read them, each entity listed once per list. Apply `removed`
/// before `added`: a component removed and added again since the last read is in both. An entity is in at most one of
/// `added` and `changed`, and `removed` may name entities the reader never saw.
struct Changes {
    std::vector<Entity> removed;
    std::vector<Entity> added;
    std::vector<Entity> changed;
};

class TableBase {
public:
    virtual ~TableBase() = default;
    TableBase() = default;
    TableBase(const TableBase &) = delete;
    TableBase &operator=(const TableBase &) = delete;

    virtual const std::string &name() const = 0;
    virtual bool contains(Entity entity) const = 0;
    virtual usize size() const = 0;
    virtual const std::vector<Entity> &entities() const = 0;
    /// Removes the entity's row if it has one.
    virtual void erase(Entity entity, u64 tick) = 0;
    /// The entities relating to `target`, in the order they were linked; null for a type that is no relation.
    virtual const std::vector<Entity> *sourcesOf(Entity target) const = 0;
    virtual Option<RelationPolicy> policy() const = 0;
    /// Unlinks the `Detach` relation of `source` through its `detach`, marking it changed.
    virtual void detach(const World &world, Entity source, u64 tick) = 0;
    virtual Result<Unit, std::string> validate(const World &world, u64 tick) const = 0;

    /// The tick of the latest change to any row, 0 before the first.
    u64 modified() const { return modified_; }

protected:
    u64 modified_{0};
};

/// The components of one type, by entity. `validate` reads the world, so it is defined after `World` (world/world.h).
template <typename T> class Table final : public TableBase {
public:
    struct Ticks {
        u64 added{};
        u64 changed{};
    };

    Table() : name_(typeName<T>()) {}

    const std::string &name() const override { return name_; }
    bool contains(Entity entity) const override { return dense(entity) != npos; }
    usize size() const override { return entities_.size(); }
    const std::vector<Entity> &entities() const override { return entities_; }

    const T *find(Entity entity) const {
        const u32 row = dense(entity);
        return row != npos ? &values_[row] : nullptr;
    }
    T *find(Entity entity) {
        const u32 row = dense(entity);
        return row != npos ? &values_[row] : nullptr;
    }
    const Ticks *ticks(Entity entity) const {
        const u32 row = dense(entity);
        return row != npos ? &ticks_[row] : nullptr;
    }

    void insert(Entity entity, T value, u64 tick) {
        if constexpr (is_relation_v<T>) {
            link(value.target(), entity);
        }
        sparse(entity.index) = static_cast<u32>(entities_.size());
        entities_.push_back(entity);
        values_.push_back(std::move(value));
        ticks_.push_back({tick, tick});
        modified_ = tick;
    }

    void replace(Entity entity, T value, u64 tick) {
        const u32 row = dense(entity);
        if constexpr (is_relation_v<T>) {
            if (values_[row].target() != value.target()) {
                unlink(values_[row].target(), entity);
                link(value.target(), entity);
            }
        }
        values_[row] = std::move(value);
        ticks_[row].changed = tick;
        modified_ = tick;
    }

    void markChanged(Entity entity, u64 tick) {
        ticks_[dense(entity)].changed = tick;
        modified_ = tick;
    }

    void erase(Entity entity, u64 tick) override {
        const u32 row = dense(entity);
        if (row == npos) {
            return;
        }
        if constexpr (is_relation_v<T>) {
            unlink(values_[row].target(), entity);
        }
        const u32 last = static_cast<u32>(entities_.size() - 1);
        if (row != last) {
            entities_[row] = entities_[last];
            values_[row] = std::move(values_[last]);
            ticks_[row] = ticks_[last];
            sparse(entities_[row].index) = row;
        }
        entities_.pop_back();
        values_.pop_back();
        ticks_.pop_back();
        sparse(entity.index) = npos;
        modified_ = tick;
        if (std::any_of(cursor_reads_.begin(), cursor_reads_.end(), [](u64 read) { return read != closed; })) {
            removed_.push_back({entity, tick});
        }
    }

    const std::vector<Entity> *sourcesOf(Entity target) const override {
        if constexpr (is_relation_v<T>) {
            static const std::vector<Entity> empty;
            const auto found = sources_.find(target);
            return found != sources_.end() ? &found->second : &empty;
        } else {
            return nullptr;
        }
    }

    Option<RelationPolicy> policy() const override {
        if constexpr (is_relation_v<T>) {
            return T::policy;
        } else {
            return none;
        }
    }

    void detach(const World &world, Entity source, u64 tick) override {
        if constexpr (is_relation_v<T>) {
            if constexpr (T::policy == RelationPolicy::Detach) {
                static_assert(detail::HasDetach<T>::value,
                              "a Detach relation has `void detach(const World &, Entity self)`");
                const u32 row = dense(source);
                unlink(values_[row].target(), source);
                values_[row].detach(world, source);
                if (values_[row].target().valid()) {
                    VERNON_PANIC("{} of {} still targets an entity after detaching", name_, describe(source));
                }
                ticks_[row].changed = tick;
                modified_ = tick;
                return;
            }
        }
        VERNON_PANIC("{} is no Detach relation", name_);
    }

    u32 openCursor() {
        const auto free = std::find(cursor_reads_.begin(), cursor_reads_.end(), closed);
        if (free != cursor_reads_.end()) {
            *free = 0;
            return static_cast<u32>(free - cursor_reads_.begin());
        }
        cursor_reads_.push_back(0);
        return static_cast<u32>(cursor_reads_.size() - 1);
    }

    void closeCursor(u32 cursor) {
        cursor_reads_[cursor] = closed;
        trimRemovals();
    }

    /// The changes since cursor `cursor` last read, which now reads at `tick`.
    Changes read(u32 cursor, u64 tick) {
        const u64 last = cursor_reads_[cursor];
        Changes changes;
        // Every row and removal is stamped no later than the table's latest change.
        if (modified_ <= last) {
            cursor_reads_[cursor] = tick;
            trimRemovals();
            return changes;
        }
        std::unordered_set<Entity> removed;
        for (const auto &[entity, removed_at] : removed_) {
            if (removed_at > last && removed.insert(entity).second) {
                changes.removed.push_back(entity);
            }
        }
        for (usize row = 0; row < entities_.size(); ++row) {
            if (ticks_[row].added > last) {
                changes.added.push_back(entities_[row]);
            } else if (ticks_[row].changed > last) {
                changes.changed.push_back(entities_[row]);
            }
        }
        cursor_reads_[cursor] = tick;
        trimRemovals();
        return changes;
    }

    Result<Unit, std::string> validate(const World &world, u64 tick) const override;

private:
    static constexpr u32 npos = std::numeric_limits<u32>::max();
    static constexpr u64 closed = std::numeric_limits<u64>::max();
    static constexpr usize page_size = 4096;
    using Page = std::array<u32, page_size>;

    u32 dense(Entity entity) const {
        const usize page = entity.index / page_size;
        if (!entity.valid() || page >= pages_.size() || pages_[page] == nullptr) {
            return npos;
        }
        const u32 row = (*pages_[page])[entity.index % page_size];
        return row != npos && entities_[row] == entity ? row : npos;
    }

    u32 &sparse(u32 index) {
        const usize page = index / page_size;
        if (page >= pages_.size()) {
            pages_.resize(page + 1);
        }
        if (pages_[page] == nullptr) {
            pages_[page] = std::make_unique<Page>();
            pages_[page]->fill(npos);
        }
        return (*pages_[page])[index % page_size];
    }

    void link(Entity target, Entity source) {
        if (target.valid()) {
            sources_[target].push_back(source);
        }
    }

    void unlink(Entity target, Entity source) {
        if (!target.valid()) {
            return;
        }
        const auto found = sources_.find(target);
        auto &sources = found->second;
        sources.erase(std::find(sources.begin(), sources.end(), source));
        if (sources.empty()) {
            sources_.erase(found);
        }
    }

    void trimRemovals() {
        u64 oldest = closed;
        for (const u64 read : cursor_reads_) {
            oldest = std::min(oldest, read);
        }
        const auto kept = std::find_if(removed_.begin(), removed_.end(),
                                       [oldest](const auto &removal) { return removal.second > oldest; });
        removed_.erase(removed_.begin(), kept);
    }

    std::string name_;
    std::vector<Entity> entities_;
    std::vector<T> values_;
    std::vector<Ticks> ticks_;
    std::vector<std::unique_ptr<Page>> pages_;
    // Removals since the oldest open cursor read, in tick order; empty while no cursor is open.
    std::vector<std::pair<Entity, u64>> removed_;
    // The tick each cursor last read at, or `closed` for a free slot.
    std::vector<u64> cursor_reads_;
    // Relations only: the sources of each target, in link order. Unlinked relations are in no list.
    std::unordered_map<Entity, std::vector<Entity>> sources_;
};

/// Follows the changes of one component type; see `World::changes`. The world must outlive it.
template <typename T> class ChangeCursor {
public:
    ChangeCursor(ChangeCursor &&other) noexcept : table_(std::exchange(other.table_, nullptr)), slot_(other.slot_) {}
    ChangeCursor &operator=(ChangeCursor &&other) noexcept {
        if (this != &other) {
            close();
            table_ = std::exchange(other.table_, nullptr);
            slot_ = other.slot_;
        }
        return *this;
    }
    ChangeCursor(const ChangeCursor &) = delete;
    ChangeCursor &operator=(const ChangeCursor &) = delete;
    ~ChangeCursor() { close(); }

private:
    friend class World;
    ChangeCursor(Table<T> *table, u32 slot) : table_(table), slot_(slot) {}
    void close() {
        if (table_ != nullptr) {
            table_->closeCursor(slot_);
        }
    }

    Table<T> *table_;
    u32 slot_;
};

} // namespace vernon::world

#endif
