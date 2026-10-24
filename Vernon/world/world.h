#ifndef VERNON_WORLD_WORLD_H
#define VERNON_WORLD_WORLD_H

#include "utils/format.hpp"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"
#include "world/entity.h"

#include <algorithm>
#include <array>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <type_traits>
#include <typeinfo>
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

template <typename T, typename = void> struct HasTypeName : std::false_type {};
template <typename T> struct HasTypeName<T, std::void_t<decltype(T::type_name)>> : std::true_type {};

template <typename T, typename = void> struct IsDerived : std::false_type {};
template <typename T> struct IsDerived<T, std::void_t<decltype(T::derived)>> : std::bool_constant<T::derived> {};

/// A type as a map key. `type_info::hash_code` hashes the type's name on every call on MSVC, so each binary computes
/// it once per type; being of the name, it agrees across binaries, as does `type_info` equality.
struct TypeKey {
    const std::type_info *info;
    usize hash;

    bool operator==(const TypeKey &other) const { return hash == other.hash && *info == *other.info; }
};

struct TypeKeyHash {
    usize operator()(const TypeKey &key) const noexcept { return key.hash; }
};

template <typename T> const TypeKey &typeKey() {
    static const TypeKey key{&typeid(T), typeid(T).hash_code()};
    return key;
}

template <typename V> using TypeMap = std::unordered_map<TypeKey, V, TypeKeyHash>;

} // namespace detail

/// A derived component, with `static constexpr bool derived = true`, is kept by the one view deriving it (world/view.h)
/// and is read-only to everything else.
template <typename T> inline constexpr bool is_derived_v = detail::IsDerived<T>::value;

/// A relation is a component whose `target()` names another entity, or no entity while it is unlinked, with static
/// `policy` and `acyclic` members.
template <typename T> inline constexpr bool is_relation_v = detail::IsRelation<T>::value;

template <typename T> std::string typeName() {
    if constexpr (detail::HasTypeName<T>::value) {
        return std::string(T::type_name);
    } else {
        return typeid(T).name();
    }
}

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

struct WorldOptions {
    /// Seeds the stream new stable ids come from; none seeds it from entropy.
    Option<u64> seed;
};

/// What the world refreshes a view through; views derive from `View` (world/view.h).
class ViewBase {
public:
    virtual ~ViewBase() = default;
    ViewBase() = default;
    ViewBase(const ViewBase &) = delete;
    ViewBase &operator=(const ViewBase &) = delete;

private:
    friend class World;
    /// Whether an input changed after `refreshed`.
    virtual bool stale(const World &world, u64 refreshed) const = 0;
    virtual void refresh(World &world) = 0;
    /// The type names of the view's inputs and of its outputs.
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
template <typename Self, typename R, typename W> class View;
template <typename Self, typename Reads, typename Base> class Trait;

/// The entities that became and stopped being members of a trait since a cursor last read, net of what happened in
/// between.
struct TraitChanges {
    std::vector<Entity> entered;
    std::vector<Entity> left;
};

/// Entities, each a set of components in a typed table per component type. A world is used by one thread at a time.
/// Reads refresh stale views, even through a `const World &`, so a world is never a `const` object.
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
    Option<Entity> find(StableId id) const;
    usize size() const { return ids_.size(); }
    u64 tick() const { return tick_; }

    template <typename T> Result<Unit, std::string> emplace(Entity entity, T value) {
        static_assert(!is_derived_v<T>, "a derived component changes only through the view deriving it");
        return emplaceRow(entity, std::move(value));
    }

    /// Replaces the entity's component, marking it changed, or emplaces it.
    template <typename T> Result<Unit, std::string> set(Entity entity, T value) {
        static_assert(!is_derived_v<T>, "a derived component changes only through the view deriving it");
        return setRow(entity, std::move(value));
    }

    /// Removes the entity's component if it has one.
    template <typename T> Result<Unit, std::string> remove(Entity entity) {
        static_assert(!is_derived_v<T>, "a derived component changes only through the view deriving it");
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
        static_assert(!is_derived_v<T>, "a derived component changes only through the view deriving it");
        Table<T> *rows = findTable<T>();
        T *value = rows != nullptr ? rows->find(entity) : nullptr;
        if (value == nullptr) {
            return none;
        }
        rows->markChanged(entity, tick_);
        return std::ref(*value);
    }

    /// Calls `visit(entity, const Ts &...)` for every entity having all of `Ts`, in the dense order of the smallest
    /// table. Emplacing, removing and destroying wait for `defer` until the outermost iteration ends. Views refresh
    /// when the outermost iteration starts and not during it, so a visit reads views as of the start.
    template <typename... Ts, typename F> void each(F &&visit) {
        static_assert(sizeof...(Ts) > 0, "each needs a component type");
        refreshViews();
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

    /// The members of trait `Self` that entered and left since `cursor` last read; defined in world/trait.h.
    template <typename Self> TraitChanges changes(TraitCursor<Self> &cursor);

    /// Adds view `V`, built from this world and `args`, as the keeper of its derived components; defined in
    /// world/view.h.
    template <typename V, typename... Args> V &addView(Args &&...args);
    /// Whether a view keeps derived component `T`.
    template <typename T> bool derives() const { return viewOf<T>() != nullptr; }
    /// The type names of the inputs of the view deriving the type named `type`; none when no view derives it.
    Option<std::vector<std::string>> derivationInputs(std::string_view type) const;

    /// The tick of the latest change to a `T` row, 0 before the first.
    template <typename T> u64 modifiedAt() const {
        const Table<T> *rows = findTable<T>();
        return rows != nullptr ? rows->modified() : 0;
    }

    /// Brings every stale view up to date; reads do so on their own, so this only moves the work to a chosen moment.
    void refreshViews() const;

    /// Runs `action` now, or when the outermost `each` ends if one is running.
    void defer(std::function<void(World &)> action);

    Result<Unit, std::string> validate() const;

private:
    template <typename R, typename W> friend class Access;
    template <typename Self, typename R, typename W> friend class View;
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

    /// Refreshes the view deriving `T` if it is stale.
    template <typename T> void current() const {
        if constexpr (is_derived_v<T>) {
            if (ViewBase *view = viewOf<T>()) {
                refresh(*view);
            }
        }
    }

    template <typename T> ViewBase *viewOf() const {
        const auto found = view_of_.find(detail::typeKey<T>());
        return found != view_of_.end() ? found->second : nullptr;
    }

    void refresh(ViewBase &view) const;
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
    u32 iterating_{0};
    bool running_deferred_{false};
    std::vector<std::function<void(World &)>> deferred_;
    // While set, reads do not refresh views: a destroy's detaches read the world as it was when the destroy began.
    bool destroying_{false};
    // After the tables, since views and trait indexes hold cursors into them and must be destroyed first.
    std::vector<std::unique_ptr<ViewBase>> views_;
    // The view deriving each derived type.
    detail::TypeMap<ViewBase *> view_of_;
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
