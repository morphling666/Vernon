#ifndef VERNON_WORLD_WORLD_H
#define VERNON_WORLD_WORLD_H

#include "utils/format.hpp"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"
#include "world/entity.h"
#include "world/event.h"
#include "world/table.h"
#include "world/type.h"

#include <algorithm>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon::world {

struct WorldOptions {
    /// Seeds the stream new stable ids come from; none seeds it from entropy.
    Option<u64> seed;
};

/// What the world refreshes a derivation through; derivations derive from `Derivation` (world/derivation.h).
class DerivationBase {
public:
    virtual ~DerivationBase() = default;
    DerivationBase() = default;
    DerivationBase(const DerivationBase &) = delete;
    DerivationBase &operator=(const DerivationBase &) = delete;

private:
    friend class World;
    /// Whether an input changed after `refreshed`.
    virtual bool stale(const World &world, u64 refreshed) const = 0;
    virtual void refresh(World &world) = 0;
    /// The type names of the derivation's inputs and of its outputs.
    virtual std::vector<std::string> inputs() const = 0;
    virtual std::vector<std::string> outputs() const = 0;

    u64 refreshed_{0};
    bool refreshing_{false};
};

/// The membership index of one trait; see `Trait` (world/trait.h).
class TraitIndexBase {
public:
    virtual ~TraitIndexBase() = default;
};

template <typename Self> class TraitIndex;
template <typename Self> class TraitCursor;
template <typename R, typename W> class Access;
template <typename Self, typename R, typename W> class Derivation;
template <typename Self, typename Reads, typename Base> class Trait;

/// The entities that became and stopped being members of a trait since a cursor last read, net of what happened in
/// between.
struct TraitChanges {
    std::vector<Entity> entered;
    std::vector<Entity> left;
};

/// Entities, each a set of components in a typed table per component type. A world is used by one thread at a time.
/// Reads refresh stale derivations, even through a `const World &`, so a world is never a `const` object.
class World {
public:
    explicit World(WorldOptions options = {});
    World(const World &) = delete;
    World &operator=(const World &) = delete;

    Entity create();
    /// An entity keeping `id`, which must be nonzero and unused.
    Result<Entity, std::string> create(StableId id);
    /// Destroys the entity with its components, the entities relating to it by a `Cascade` relation, recursively, and
    /// removes or detaches the `Unlink` and `Detach` relations to any of them from the entities that remain.
    Result<Unit, std::string> destroy(Entity entity);

    bool alive(Entity entity) const;
    Option<StableId> id(Entity entity) const;
    /// Gives the entity `id` in place of its own; `id` must be nonzero and unused. For ids that follow from where an
    /// entity was made rather than from the id stream, such as a prefab part's.
    Result<Unit, std::string> setId(Entity entity, StableId id);
    Option<Entity> find(StableId id) const;
    /// The living entities, in index order.
    std::vector<Entity> entities() const;
    usize size() const { return ids_.size(); }
    u64 tick() const { return tick_; }

    template <typename T> Result<Unit, std::string> emplace(Entity entity, T value) {
        static_assert(!is_derived_v<T>, "a derived component changes only through the derivation deriving it");
        return emplaceRow(entity, std::move(value));
    }

    /// Replaces the entity's component, marking it changed, or emplaces it.
    template <typename T> Result<Unit, std::string> set(Entity entity, T value) {
        static_assert(!is_derived_v<T>, "a derived component changes only through the derivation deriving it");
        return setRow(entity, std::move(value));
    }

    /// Removes the entity's component if it has one.
    template <typename T> Result<Unit, std::string> remove(Entity entity) {
        static_assert(!is_derived_v<T>, "a derived component changes only through the derivation deriving it");
        return removeRow<T>(entity);
    }

    template <typename T> bool has(Entity entity) const {
        current<T>();
        const Table<T> *rows = findTable<T>();
        return rows != nullptr && rows->contains(entity);
    }
    template <typename... Ts> bool hasAll(Entity entity) const { return (has<Ts>(entity) && ...); }

    template <typename T> ConstOptionRef<T> get(Entity entity) const {
        current<T>();
        const Table<T> *rows = findTable<T>();
        const T *value = rows != nullptr ? rows->find(entity) : nullptr;
        if (value == nullptr) {
            return none;
        }
        return std::cref(*value);
    }

    /// The entity's component, marked changed.
    template <typename T> OptionRef<T> write(Entity entity) {
        static_assert(!is_relation_v<T>, "relations change through set, which keeps their reverse index");
        static_assert(!is_derived_v<T>, "a derived component changes only through the derivation deriving it");
        Table<T> *rows = findTable<T>();
        T *value = rows != nullptr ? rows->find(entity) : nullptr;
        if (value == nullptr) {
            return none;
        }
        rows->markChanged(entity, tick_);
        return std::ref(*value);
    }

    /// Calls `visit(entity, const Ts &...)` for every entity having all of `Ts`, in the dense order of the smallest
    /// table. Emplacing, removing and destroying wait for `defer` until the outermost iteration ends. Derivations
    /// refresh when the outermost iteration starts and not during it, so a visit reads derived components as of the
    /// start.
    template <typename... Ts, typename F> void each(F &&visit) {
        static_assert(sizeof...(Ts) > 0, "each needs a component type");
        refreshDerivations();
        const World &self = *this;
        eachRow(visit, self.findTable<Ts>()...);
    }

    /// The entities whose relation `R` targets `target`, in the order they were linked.
    template <typename R> const std::vector<Entity> &sources(Entity target) const {
        static_assert(is_relation_v<R>, "sources lists the entities relating to a target");
        static const std::vector<Entity> empty;
        const Table<R> *rows = findTable<R>();
        return rows != nullptr ? *rows->sourcesOf(target) : empty;
    }

    /// A cursor whose first read reports every row of `T` as added.
    template <typename T> ChangeCursor<T> cursor() {
        Table<T> &rows = table<T>();
        return ChangeCursor<T>(&rows, rows.openCursor());
    }

    /// The rows of `T` added, changed and removed since `cursor` last read. Advances the tick, so changes made after
    /// this read show in the next one.
    template <typename T> Changes changes(ChangeCursor<T> &cursor) {
        current<T>();
        if (cursor.table_ != findTable<T>()) {
            VERNON_PANIC("a change cursor of {} reads a world it was not opened on", typeName<T>());
        }
        Changes changes = cursor.table_->read(cursor.slot_, tick_);
        ++tick_;
        return changes;
    }

    /// Publishes `event` to the cursors open over events of `T`.
    template <typename T> void publish(T event) { eventQueue<T>(eventName<T>()).push(std::move(event)); }

    /// A cursor whose first read visits the events of `T` published after it opened.
    template <typename T> EventCursor<T> eventCursor() {
        EventQueue<T> &queue = eventQueue<T>(eventName<T>());
        return EventCursor<T>(&queue, queue.openCursor());
    }

    /// Visits, as `visit(const T &)`, the events of `T` published since `cursor` last read, in the order published; see
    /// `EventQueue::read`.
    template <typename T, typename F> usize events(EventCursor<T> &cursor, F &&visit) {
        if (cursor.queue_ != &eventQueue<T>(eventName<T>())) {
            VERNON_PANIC("an event cursor of {} reads a world it was not opened on", eventName<T>());
        }
        return cursor.queue_->read(cursor.slot_, std::forward<F>(visit));
    }

    /// The events named `name`, kept as `T`, as a binding names events at run time; panics when they are kept as
    /// another type.
    template <typename T> EventQueue<T> &eventQueue(const std::string &name) {
        auto found = event_queues_.find(name);
        if (found == event_queues_.end()) {
            found = event_queues_.emplace(name, std::make_unique<EventQueue<T>>()).first;
        }
        auto *queue = dynamic_cast<EventQueue<T> *>(found->second.get());
        if (queue == nullptr) {
            VERNON_PANIC("{} are kept as another type", name);
        }
        return *queue;
    }

    /// The members of trait `Self` that entered and left since `cursor` last read; defined in world/trait.h.
    template <typename Self> TraitChanges changes(TraitCursor<Self> &cursor);

    /// Adds derivation `D`, built from this world and `args`, as the keeper of its derived components; defined in
    /// world/derivation.h.
    template <typename D, typename... Args> D &addDerivation(Args &&...args);
    /// Whether a derivation keeps derived component `T`.
    template <typename T> bool derives() const { return derivationOf<T>() != nullptr; }
    /// The type names of the inputs of the derivation deriving the type named `type`; none when none derives it.
    Option<std::vector<std::string>> derivationInputs(std::string_view type) const;

    /// The tick of the latest change to a `T` row, 0 before the first.
    template <typename T> u64 modifiedAt() const {
        const Table<T> *rows = findTable<T>();
        return rows != nullptr ? rows->modified() : 0;
    }

    /// Brings every stale derivation up to date; reads do so on their own, so this only moves the work to a chosen
    /// moment.
    void refreshDerivations() const;

    /// Runs `action` now, or when the outermost `each` ends if one is running.
    void defer(std::function<void(World &)> action);

    Result<Unit, std::string> validate() const;

private:
    template <typename R, typename W> friend class Access;
    template <typename Self, typename R, typename W> friend class Derivation;
    template <typename Self, typename Reads, typename Base> friend class Trait;

    template <typename T> Result<Unit, std::string> emplaceRow(Entity entity, T value) {
        static_assert(std::is_same_v<T, std::decay_t<T>>, "components are stored by value");
        if (!alive(entity)) {
            return Err(describe(entity) + " is not alive to take a " + typeName<T>());
        }
        Table<T> &rows = table<T>();
        if (rows.contains(entity)) {
            return Err(describe(entity) + " already has a " + typeName<T>());
        }
        auto linked = checkRelation(entity, value);
        if (!linked) {
            return linked;
        }
        requireNotIterating("emplace");
        rows.insert(entity, std::move(value), tick_);
        return Ok(unit);
    }

    template <typename T> Result<Unit, std::string> setRow(Entity entity, T value) {
        if (!alive(entity)) {
            return Err(describe(entity) + " is not alive to set a " + typeName<T>());
        }
        Table<T> &rows = table<T>();
        if (!rows.contains(entity)) {
            return emplaceRow(entity, std::move(value));
        }
        auto linked = checkRelation(entity, value);
        if (!linked) {
            return linked;
        }
        rows.replace(entity, std::move(value), tick_);
        return Ok(unit);
    }

    template <typename T> Result<Unit, std::string> removeRow(Entity entity) {
        if (!alive(entity)) {
            return Err(describe(entity) + " is not alive to remove a " + typeName<T>());
        }
        Table<T> *rows = findTable<T>();
        if (rows != nullptr && rows->contains(entity)) {
            requireNotIterating("remove");
            rows->erase(entity, tick_);
        }
        return Ok(unit);
    }

    /// Refreshes the derivation deriving `T` if it is stale.
    template <typename T> void current() const {
        if constexpr (is_derived_v<T>) {
            if (DerivationBase *derivation = derivationOf<T>()) {
                refresh(*derivation);
            }
        }
    }

    template <typename T> DerivationBase *derivationOf() const {
        const auto found = derivation_of_.find(detail::typeKey<T>());
        return found != derivation_of_.end() ? found->second : nullptr;
    }

    void refresh(DerivationBase &derivation) const;
    template <typename Self> TraitIndex<Self> &traitIndex();

    static constexpr u32 npos = std::numeric_limits<u32>::max();

    struct Slot {
        u32 generation{1};
        bool alive{false};
        StableId id{};
        u32 next_free{npos};
    };

    class IterationScope {
    public:
        explicit IterationScope(World &world) : world_(world) { ++world_.iterating_; }
        IterationScope(const IterationScope &) = delete;
        IterationScope &operator=(const IterationScope &) = delete;
        ~IterationScope() {
            if (--world_.iterating_ == 0) {
                world_.runDeferred();
            }
        }

    private:
        World &world_;
    };

    /// Visits the entities in every table of `tables`; none while one is missing.
    template <typename F, typename... Ts> void eachRow(F &visit, const Table<Ts> *...tables) {
        if (((tables == nullptr) || ...)) {
            return;
        }
        const TableBase *smallest = nullptr;
        ((smallest = smallest == nullptr || tables->size() < smallest->size() ? tables : smallest), ...);
        const std::vector<Entity> &driving = smallest->entities();
        const IterationScope scope(*this);
        for (usize row = 0; row < driving.size(); ++row) {
            const Entity entity = driving[row];
            if ((tables->contains(entity) && ...)) {
                visit(entity, *tables->find(entity)...);
            }
        }
    }

    template <typename T> Table<T> *findTable() {
        const auto found = tables_.find(detail::typeKey<T>());
        return found != tables_.end() ? static_cast<Table<T> *>(found->second.get()) : nullptr;
    }
    template <typename T> const Table<T> *findTable() const {
        const auto found = tables_.find(detail::typeKey<T>());
        return found != tables_.end() ? static_cast<const Table<T> *>(found->second.get()) : nullptr;
    }
    template <typename T> Table<T> &table() {
        Table<T> *rows = findTable<T>();
        if (rows != nullptr) {
            return *rows;
        }
        auto created = std::make_unique<Table<T>>();
        rows = created.get();
        order_.push_back(rows);
        tables_.emplace(detail::typeKey<T>(), std::move(created));
        return *rows;
    }

    template <typename T> Result<Unit, std::string> checkRelation(Entity entity, const T &value) const {
        if constexpr (is_relation_v<T>) {
            const Entity target = value.target();
            if (!target.valid()) {
                return Ok(unit);
            }
            if (!alive(target)) {
                return Err(describe(entity) + "'s " + typeName<T>() + " targets " + describe(target) +
                           ", which is not alive");
            }
            if constexpr (T::acyclic) {
                const Table<T> *rows = findTable<T>();
                for (Entity at = target; at.valid();) {
                    if (at == entity) {
                        return Err(describe(entity) + "'s " + typeName<T>() + " to " + describe(target) +
                                   " closes a cycle");
                    }
                    const T *next = rows != nullptr ? rows->find(at) : nullptr;
                    at = next != nullptr ? next->target() : Entity{};
                }
            }
        }
        return Ok(unit);
    }

    void requireNotIterating(const char *operation) const;
    void runDeferred();
    StableId nextId();
    Entity allocate(StableId id);

    std::vector<Slot> slots_;
    u32 free_head_{npos};
    std::unordered_map<StableId, u32> ids_;
    u64 id_state_;
    // Every mutation stamps the current tick; each change read advances it.
    u64 tick_{1};
    detail::TypeMap<std::unique_ptr<TableBase>> tables_;
    // Tables in creation order, so destroying and validating visit them deterministically.
    std::vector<TableBase *> order_;
    std::unordered_map<std::string, std::unique_ptr<EventQueueBase>> event_queues_;
    u32 iterating_{0};
    bool running_deferred_{false};
    std::vector<std::function<void(World &)>> deferred_;
    // While set, reads do not refresh derivations: a destroy's detaches read the world as it was when the destroy
    // began.
    bool destroying_{false};
    // After the tables, since derivations and trait indexes hold cursors into them and must be destroyed first.
    std::vector<std::unique_ptr<DerivationBase>> derivations_;
    // The derivation deriving each derived type.
    detail::TypeMap<DerivationBase *> derivation_of_;
    detail::TypeMap<std::unique_ptr<TraitIndexBase>> traits_;
};

template <typename T> Result<Unit, std::string> Table<T>::validate(const World &world, u64 tick) const {
    if (values_.size() != entities_.size() || ticks_.size() != entities_.size()) {
        return Err(name_ + " table columns differ in length");
    }
    for (usize row = 0; row < entities_.size(); ++row) {
        const Entity entity = entities_[row];
        const std::string who = name_ + " of " + describe(entity);
        if (!world.alive(entity)) {
            return Err(who + " belongs to a dead entity");
        }
        if (dense(entity) != row) {
            return Err(who + " does not round-trip through the sparse index");
        }
        if (ticks_[row].added > ticks_[row].changed || ticks_[row].changed > tick) {
            return Err(who + " has ticks out of order");
        }
    }
    usize mapped = 0;
    for (const auto &page : pages_) {
        if (page != nullptr) {
            mapped +=
                static_cast<usize>(std::count_if(page->begin(), page->end(), [](u32 row) { return row != npos; }));
        }
    }
    if (mapped != entities_.size()) {
        return Err(name_ + " sparse index maps rows the table does not hold");
    }
    const bool open = std::any_of(cursor_reads_.begin(), cursor_reads_.end(), [](u64 read) { return read != closed; });
    if (!open && !removed_.empty()) {
        return Err(name_ + " logs removals no cursor reads");
    }
    for (usize at = 1; at < removed_.size(); ++at) {
        if (removed_[at - 1].second > removed_[at].second) {
            return Err(name_ + " removal log is out of tick order");
        }
    }
    if constexpr (is_relation_v<T>) {
        usize linked = 0;
        for (const auto &[target, sources] : sources_) {
            if (sources.empty()) {
                return Err(name_ + " keeps an empty source list");
            }
            for (const Entity source : sources) {
                const T *relation = find(source);
                if (relation == nullptr || relation->target() != target) {
                    return Err(name_ + " reverse index lists " + describe(source) + " under the wrong target");
                }
            }
            linked += sources.size();
        }
        const auto targeting = static_cast<usize>(
            std::count_if(values_.begin(), values_.end(), [](const T &relation) { return relation.target().valid(); }));
        if (linked != targeting) {
            return Err(name_ + " reverse index misses sources");
        }
        for (usize row = 0; row < entities_.size(); ++row) {
            if (values_[row].target().valid() && !world.alive(values_[row].target())) {
                return Err(name_ + " of " + describe(entities_[row]) + " targets a dead entity");
            }
            if constexpr (T::acyclic) {
                Entity at = values_[row].target();
                for (usize step = 0; step <= entities_.size() && at.valid(); ++step) {
                    if (at == entities_[row]) {
                        return Err(name_ + " of " + describe(entities_[row]) + " is on a cycle");
                    }
                    const T *next = find(at);
                    at = next != nullptr ? next->target() : Entity{};
                }
            }
        }
    }
    return Ok(unit);
}

} // namespace vernon::world

#endif
