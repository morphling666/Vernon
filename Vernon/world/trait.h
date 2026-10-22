#ifndef VERNON_WORLD_TRAIT_H
#define VERNON_WORLD_TRAIT_H

#include "world/world.h"

#include <array>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon::world {

/// The components a trait reads; a `const` one is read-only through the trait.
template <typename... Cs> struct Reads {};

namespace detail {

template <typename A, typename B> struct ConcatReads;
template <typename... As, typename... Bs> struct ConcatReads<Reads<As...>, Reads<Bs...>> {
    using type = Reads<As..., Bs...>;
};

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

    bool hasAny() const { return (world_.has<std::remove_const_t<Cs>>(entity_) || ...); }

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
    World &world() const { return *world_; }

protected:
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
/// trait the polymorphism over it. `R` lists every component the trait reads and `Base` is the trait it refines.
/// `Self` has `static Result<Unit, std::string> accepts(const Access &)`, any logic over the components it and its
/// bases read and their values, returning why an entity is not one. An entity is a member when it has a component the
/// trait reads and its bases and `accepts` take it. Because `accepts` reads nothing else, the world keeps each trait's
/// members current from the changes to those components alone, and reports entering and leaving through
/// `TraitCursor`. A trait holds its world and entity only, so it copies freely and keeps its state in components.
template <typename Self, typename R, typename Base = TraitHandle> class Trait : public Base {
public:
    using Base::Base;
    using AllReads = typename detail::ConcatReads<typename Base::AllReads, R>::type;
    using Access = ReadView<AllReads>;

    /// Why the entity is not one, or nothing when it is.
    static Result<Unit, std::string> evaluate(const World &world, Entity entity) {
        if (!world.alive(entity)) {
            return Err(std::string("is not alive"));
        }
        const Access access(world, entity);
        if (!access.hasAny()) {
            return Err("has none of the components " + typeName<Self>() + " reads");
        }
        if constexpr (!std::is_same_v<Base, TraitHandle>) {
            auto base = Base::evaluate(world, entity);
            if (!base) {
                return base;
            }
        }
        return Self::accepts(access);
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
        world.refreshViews();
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
};

/// The trait of the entities having all of `Cs`: `class Body : public Aspect<Body, Collider, const RigidBody>`.
template <typename Self, typename... Cs> class Aspect : public Trait<Self, Reads<Cs...>> {
public:
    using Trait<Self, Reads<Cs...>>::Trait;

    static Result<Unit, std::string> accepts(const ReadView<Reads<Cs...>> &access) {
        const std::array<std::pair<bool, std::string (*)()>, sizeof...(Cs)> listed{
            std::pair{access.template has<std::remove_const_t<Cs>>(), &typeName<std::remove_const_t<Cs>>}...};
        for (const auto &[present, name] : listed) {
            if (!present) {
                return Err("has no " + name());
            }
        }
        return Ok(unit);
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
                for (const Entity entity : *list) {
                    if (seen.insert(entity).second) {
                        touched.push_back(entity);
                    }
                }
            }
        };
        std::apply([&](auto &...cursor) { (collect(world.changes(cursor)), ...); }, cursors_);
        for (const Entity entity : touched) {
            const bool member = Self::evaluate(world, entity).is_ok();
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
    const std::type_index key(typeid(Self));
    auto found = traits_.find(key);
    if (found == traits_.end()) {
        found = traits_.emplace(key, std::make_unique<TraitIndex<Self>>(*this)).first;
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
