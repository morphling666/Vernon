#ifndef VERNON_WORLD_TRAIT_H
#define VERNON_WORLD_TRAIT_H

#include "world/world.h"

#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon::world {

/// The components a trait reads, each one the trait needs unless wrapped; a `const` one is read-only through the trait.
template <typename... Entries> struct Reads {};

/// A component a trait reads when the entity has it, without needing it.
template <typename C> struct Optional {};

/// Components a trait needs at least one of.
template <typename... Cs> struct AnyOf {};

namespace detail {

template <typename... Rs> struct ConcatReads {
    using type = Reads<>;
};
template <typename... Cs> struct ConcatReads<Reads<Cs...>> {
    using type = Reads<Cs...>;
};
template <typename... As, typename... Bs, typename... Rest> struct ConcatReads<Reads<As...>, Reads<Bs...>, Rest...> {
    using type = typename ConcatReads<Reads<As..., Bs...>, Rest...>::type;
};

/// What one entry of `Reads` makes a trait read and need.
template <typename E> struct Entry {
    using Components = Reads<E>;
    static constexpr bool needs = true;
    static bool holds(const World &world, Entity entity) { return world.has<std::remove_const_t<E>>(entity); }
    static std::string missing() { return "has no " + typeName<std::remove_const_t<E>>(); }
};

template <typename C> struct Entry<Optional<C>> {
    using Components = Reads<C>;
    static constexpr bool needs = false;
    static bool holds(const World &, Entity) { return true; }
    static std::string missing() { return {}; }
};

template <typename... Cs> struct Entry<AnyOf<Cs...>> {
    static_assert(sizeof...(Cs) > 1, "AnyOf names more than one component");
    using Components = Reads<Cs...>;
    static constexpr bool needs = true;
    static bool holds(const World &world, Entity entity) { return (world.has<std::remove_const_t<Cs>>(entity) || ...); }
    static std::string missing() {
        std::string names;
        ((names += (names.empty() ? "" : ", ") + typeName<std::remove_const_t<Cs>>()), ...);
        return "has none of " + names;
    }
};

template <typename R> struct EntriesOf;
template <typename... Es> struct EntriesOf<Reads<Es...>> {
    using Components = typename ConcatReads<typename Entry<Es>::Components...>::type;
    static constexpr bool needs_any = (Entry<Es>::needs || ...);

    static bool holdAll(const World &world, Entity entity) { return (Entry<Es>::holds(world, entity) && ...); }

    /// The first entry the entity lacks.
    static Result<Unit, std::string> requireAll(const World &world, Entity entity) {
        std::string missing;
        if (((Entry<Es>::holds(world, entity) || (missing = Entry<Es>::missing(), false)) && ...)) {
            return Ok(unit);
        }
        return Err(std::move(missing));
    }
};

template <typename T, typename = void> struct HasAccepts : std::false_type {};
template <typename T> struct HasAccepts<T, std::void_t<decltype(&T::accepts)>> : std::true_type {};

template <typename T, typename R> struct ReadsType;
template <typename T, typename... Cs>
struct ReadsType<T, Reads<Cs...>> : std::bool_constant<(std::is_same_v<T, std::remove_const_t<Cs>> || ...)> {};

template <typename T, typename R> struct WritesType;
template <typename T, typename... Cs>
struct WritesType<T, Reads<Cs...>> : std::bool_constant<(std::is_same_v<T, Cs> || ...)> {};

} // namespace detail

/// Read access to the components in `R`, for a trait's `accepts`: reading any other does not compile.
template <typename R> class ReadView;

template <typename... Cs> class ReadView<Reads<Cs...>> {
public:
    ReadView(const World &world, Entity entity) : world_(world), entity_(entity) {}

    Entity entity() const { return entity_; }

    template <typename... Ts> bool has() const {
        static_assert((detail::ReadsType<Ts, Reads<Cs...>>::value && ...), "the trait does not read this component");
        return world_.hasAll<Ts...>(entity_);
    }

    template <typename T> ConstOptionRef<T> find() const {
        static_assert(detail::ReadsType<T, Reads<Cs...>>::value, "the trait does not read this component");
        return world_.get<T>(entity_);
    }

    /// Panics when the entity lacks the component; check `has` first.
    template <typename T> const T &get() const {
        return find<T>().expect("a trait reads a component its entity has").get();
    }

private:
    const World &world_;
    Entity entity_;
};

/// The world and entity every trait holds, and nothing else.
class TraitHandle {
    class Token {
        Token() {}
        friend class TraitHandle;
    };

public:
    using AllReads = Reads<>;

    TraitHandle(Token, World &world, Entity entity) : world_(&world), entity_(entity) {}

    Entity entity() const { return entity_; }

protected:
    /// Only the trait's own members reach the world, through the components it declares.
    World &world() const { return *world_; }

    template <typename Self> static Self view(World &world, Entity entity) {
        static_assert(std::is_base_of_v<TraitHandle, Self>, "a trait derives from Trait");
        static_assert(sizeof(Self) == sizeof(TraitHandle), "a trait keeps its state in components, not in members");
        return Self(Token(), world, entity);
    }

private:
    World *world_;
    Entity entity_;
};

/// A view of an entity as one kind of thing, holding that kind's behavior: an entity is a composition of components, a
/// trait the polymorphism over it. `R` lists the components the trait reads and `Base` is the trait it refines. An
/// entity is a member when its base takes it, it has every component `R` needs, and, if `Self` has a public
/// `static Result<Unit, std::string> accepts(const Access &)`, that takes it: any logic over the values of the
/// components it and its bases read, returning why an entity is not one. Because membership reads nothing else, the
/// world keeps each trait's members current from the changes to those components alone, and reports entering and
/// leaving through `TraitCursor`. A trait holds its world and entity only, so it copies freely and keeps its state in
/// components.
template <typename Self, typename R, typename Base = TraitHandle> class Trait : public Base {
    static_assert(!std::is_same_v<Base, TraitHandle> || detail::EntriesOf<R>::needs_any,
                  "a trait refining no other needs a component, or it would take entities its index never sees");

public:
    using Base::Base;
    using AllReads =
        typename detail::ConcatReads<typename Base::AllReads, typename detail::EntriesOf<R>::Components>::type;
    using Access = ReadView<AllReads>;

    /// Why the entity is not one, or nothing when it is.
    static Result<Unit, std::string> evaluate(const World &world, Entity entity) {
        if (!world.alive(entity)) {
            return Err(std::string("is not alive"));
        }
        if constexpr (!std::is_same_v<Base, TraitHandle>) {
            auto base = Base::evaluate(world, entity);
            if (!base) {
                return base;
            }
        }
        auto needed = detail::EntriesOf<R>::requireAll(world, entity);
        if (!needed) {
            return needed;
        }
        if constexpr (declaresAccepts()) {
            return Self::accepts(Access(world, entity));
        } else {
            return Ok(unit);
        }
    }

    /// Whether the entity is one: `evaluate` without building the reason.
    static bool admits(const World &world, Entity entity) {
        if (!world.alive(entity)) {
            return false;
        }
        if constexpr (!std::is_same_v<Base, TraitHandle>) {
            if (!Base::admits(world, entity)) {
                return false;
            }
        }
        if (!detail::EntriesOf<R>::holdAll(world, entity)) {
            return false;
        }
        if constexpr (declaresAccepts()) {
            return Self::accepts(Access(world, entity)).is_ok();
        } else {
            return true;
        }
    }

    /// Whether which components an entity has decides its membership alone, so a changed value moves no entity in or
    /// out: no trait up the chain has an `accepts`.
    static constexpr bool byPresence() {
        if constexpr (std::is_same_v<Base, TraitHandle>) {
            return !declaresAccepts();
        } else {
            return !declaresAccepts() && Base::byPresence();
        }
    }

    static Result<Self, std::string> cast(World &world, Entity entity) {
        auto accepted = evaluate(world, entity);
        if (!accepted) {
            return Err(describe(entity) + " " + accepted.unwrap_err());
        }
        return Ok(TraitHandle::view<Self>(world, entity));
    }

    /// Calls `visit(Self)` for every member as of the call. Like `World::each`, emplacing, removing and destroying wait
    /// for `defer`.
    template <typename F> static void each(World &world, F &&visit) {
        world.refreshDerivations();
        TraitIndex<Self> &index = world.template traitIndex<Self>();
        index.flush(world);
        const std::vector<Entity> members = index.members();
        const World::IterationScope scope(world);
        for (const Entity entity : members) {
            visit(TraitHandle::view<Self>(world, entity));
        }
    }

    /// A cursor whose first read reports every member as entered.
    static TraitCursor<Self> cursor(World &world) {
        TraitIndex<Self> &index = world.template traitIndex<Self>();
        return TraitCursor<Self>(&index, index.openCursor());
    }

    template <typename T> bool has() const {
        static_assert(detail::ReadsType<T, AllReads>::value, "the trait does not read this component");
        return this->world().template has<T>(this->entity());
    }

    template <typename T> ConstOptionRef<T> find() const {
        static_assert(detail::ReadsType<T, AllReads>::value, "the trait does not read this component");
        return this->world().template get<T>(this->entity());
    }

    /// A component the trait's `accepts` guarantees; panics when the entity lacks it.
    template <typename T> const T &get() const {
        return find<T>().expect("a trait's entity keeps the components its cast checked").get();
    }

    /// A component the trait's `accepts` guarantees, marked changed; panics when the entity lacks it.
    template <typename T> T &write() const {
        static_assert(detail::WritesType<T, AllReads>::value, "the trait does not list this component as writable");
        return this->world()
            .template write<T>(this->entity())
            .expect("a trait's entity keeps the components its cast checked")
            .get();
    }

private:
    /// Whether `Self` has an `accepts` of its own rather than none or its base's.
    static constexpr bool declaresAccepts() {
        if constexpr (!detail::HasAccepts<Self>::value) {
            return false;
        } else if constexpr (!detail::HasAccepts<Base>::value) {
            return true;
        } else if constexpr (!std::is_same_v<decltype(&Self::accepts), decltype(&Base::accepts)>) {
            return true;
        } else {
            return &Self::accepts != &Base::accepts;
        }
    }
};

/// The members of trait `Self`, re-evaluated for the entities whose read components changed since the last flush.
template <typename Self> class TraitIndex final : public TraitIndexBase {
public:
    explicit TraitIndex(World &world) : cursors_(open(world, typename Self::AllReads{})) {}

    void flush(World &world) {
        std::vector<Entity> touched;
        std::unordered_set<Entity> seen;
        const auto collect = [&](const Changes &changes) {
            for (const auto *list : {&changes.removed, &changes.added, &changes.changed}) {
                if (Self::byPresence() && list == &changes.changed) {
                    continue;
                }
                for (const Entity entity : *list) {
                    if (seen.insert(entity).second) {
                        touched.push_back(entity);
                    }
                }
            }
        };
        std::apply([&](auto &...cursor) { (collect(world.changes(cursor)), ...); }, cursors_);
        for (const Entity entity : touched) {
            const bool member = Self::admits(world, entity);
            const auto found = rows_.find(entity);
            if (member && found == rows_.end()) {
                rows_.emplace(entity, static_cast<u32>(members_.size()));
                members_.push_back(entity);
            } else if (!member && found != rows_.end()) {
                const u32 row = found->second;
                rows_.erase(found);
                if (row + 1 != members_.size()) {
                    members_[row] = members_.back();
                    rows_[members_[row]] = row;
                }
                members_.pop_back();
            }
        }
    }

    const std::vector<Entity> &members() const { return members_; }

    u32 openCursor() {
        for (u32 slot = 0; slot < open_.size(); ++slot) {
            if (!open_[slot]) {
                open_[slot] = true;
                seen_[slot].clear();
                return slot;
            }
        }
        open_.push_back(true);
        seen_.emplace_back();
        return static_cast<u32>(seen_.size() - 1);
    }

    void closeCursor(u32 slot) {
        open_[slot] = false;
        seen_[slot].clear();
    }

    /// The members entered and left since slot `slot` last read; call after `flush`.
    TraitChanges read(u32 slot) {
        TraitChanges changes;
        std::vector<Entity> &seen = seen_[slot];
        const std::unordered_set<Entity> before(seen.begin(), seen.end());
        for (const Entity entity : members_) {
            if (before.count(entity) == 0) {
                changes.entered.push_back(entity);
            }
        }
        for (const Entity entity : seen) {
            if (rows_.count(entity) == 0) {
                changes.left.push_back(entity);
            }
        }
        seen = members_;
        return changes;
    }

private:
    template <typename... Cs> static auto open(World &world, Reads<Cs...>) {
        return std::tuple<ChangeCursor<std::remove_const_t<Cs>>...>{world.cursor<std::remove_const_t<Cs>>()...};
    }

    decltype(open(std::declval<World &>(), typename Self::AllReads{})) cursors_;
    std::vector<Entity> members_;
    std::unordered_map<Entity, u32> rows_;
    // Per cursor slot: the members at its last read, in member order.
    std::vector<std::vector<Entity>> seen_;
    std::vector<bool> open_;
};

/// Follows the members of trait `Self` entering and leaving; see `World::changes`. The world must outlive it.
template <typename Self> class TraitCursor {
public:
    TraitCursor(TraitCursor &&other) noexcept : index_(std::exchange(other.index_, nullptr)), slot_(other.slot_) {}
    TraitCursor &operator=(TraitCursor &&other) noexcept {
        if (this != &other) {
            close();
            index_ = std::exchange(other.index_, nullptr);
            slot_ = other.slot_;
        }
        return *this;
    }
    TraitCursor(const TraitCursor &) = delete;
    TraitCursor &operator=(const TraitCursor &) = delete;
    ~TraitCursor() { close(); }

private:
    friend class World;
    template <typename, typename, typename> friend class Trait;
    TraitCursor(TraitIndex<Self> *index, u32 slot) : index_(index), slot_(slot) {}
    void close() {
        if (index_ != nullptr) {
            index_->closeCursor(slot_);
        }
    }

    TraitIndex<Self> *index_;
    u32 slot_;
};

template <typename Self> TraitIndex<Self> &World::traitIndex() {
    auto found = traits_.find(detail::typeKey<Self>());
    if (found == traits_.end()) {
        found = traits_.emplace(detail::typeKey<Self>(), std::make_unique<TraitIndex<Self>>(*this)).first;
    }
    return static_cast<TraitIndex<Self> &>(*found->second);
}

template <typename Self> TraitChanges World::changes(TraitCursor<Self> &cursor) {
    if (cursor.index_ != &traitIndex<Self>()) {
        VERNON_PANIC("a trait cursor of {} reads a world it was not opened on", typeName<Self>());
    }
    cursor.index_->flush(*this);
    return cursor.index_->read(cursor.slot_);
}

} // namespace vernon::world

#endif
