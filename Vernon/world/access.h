#ifndef VERNON_WORLD_ACCESS_H
#define VERNON_WORLD_ACCESS_H

#include "world/trait.h"

#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace vernon::world {

/// The components a derivation or system writes; it reads them too.
template <typename... Cs> struct Writes {};

namespace detail {

template <typename C> struct IsPlainRead : std::true_type {};
template <typename C> struct IsPlainRead<Optional<C>> : std::false_type {};
template <typename... Cs> struct IsPlainRead<AnyOf<Cs...>> : std::false_type {};

template <typename T, typename W> struct InWrites;
template <typename T, typename... Cs>
struct InWrites<T, Writes<Cs...>> : std::bool_constant<(std::is_same_v<T, Cs> || ...)> {};

template <typename T> struct IsEvents : std::false_type {};
template <typename T> struct IsEvents<Events<T>> : std::true_type {};

template <typename T> std::string accessName() {
    using Plain = std::remove_const_t<T>;
    if constexpr (IsEvents<Plain>::value) {
        return eventName<typename Plain::Event>();
    } else {
        return typeName<Plain>();
    }
}

template <typename... Ts> std::vector<std::string> typeNames() { return {accessName<Ts>()...}; }

/// The names of the entries of `Ts` that are events, or that are not.
template <bool events, typename... Ts> std::vector<std::string> namesWhere() {
    std::vector<std::string> names;
    ((IsEvents<std::remove_const_t<Ts>>::value == events ? names.push_back(accessName<Ts>()) : void()), ...);
    return names;
}

} // namespace detail

/// The part of a world a derivation, a system or a helper they call may touch, checked at compile time: it reads the
/// components `Reads` and `Writes` list and writes those `Writes` lists. It converts to any access reading and writing
/// no more, so a helper declares what it touches by the access it takes. Only a derivation's access writes derived
/// components. The world must outlive it.
template <typename R, typename W = Writes<>> class Access;

template <typename... Rs, typename... Ws> class Access<Reads<Rs...>, Writes<Ws...>> {
    static_assert((detail::IsPlainRead<Rs>::value && ...), "Optional and AnyOf are trait membership, not access");
    static_assert((!std::is_const_v<Ws> && ...), "a written component is not const");

public:
    template <typename T>
    static constexpr bool reads =
        detail::ReadsType<T, Reads<Rs...>>::value || detail::InWrites<T, Writes<Ws...>>::value;
    template <typename T> static constexpr bool writes = detail::InWrites<T, Writes<Ws...>>::value;

    // NOLINTNEXTLINE(google-explicit-constructor): any code holding the world may call a helper declaring its access.
    Access(World &world) : world_(&world) {
        static_assert(!(is_derived_v<Ws> || ...),
                      "a derived component is written only through its derivation's access");
    }

    template <typename R2, typename W2>
    // NOLINTNEXTLINE(google-explicit-constructor): narrowing is checked, so it is implicit like a derived-to-base cast.
    operator Access<R2, W2>() const {
        static_assert(readsAll(R2{}), "the access does not read a component it is narrowed to");
        static_assert(writesAll(W2{}), "the access does not write a component it is narrowed to");
        return Access<R2, W2>(typename Access<R2, W2>::Token{}, *world_);
    }

    /// The type names this access reads, the written components included, and the event names it reads.
    static std::vector<std::string> readNames() {
        std::vector<std::string> names = detail::typeNames<Rs...>();
        for (std::string &name : detail::namesWhere<false, Ws...>()) {
            names.push_back(std::move(name));
        }
        return names;
    }
    /// The components this access writes, and the event names it publishes.
    static std::vector<std::string> writeNames() { return detail::namesWhere<false, Ws...>(); }
    static std::vector<std::string> publishNames() { return detail::namesWhere<true, Ws...>(); }

    bool alive(Entity entity) const { return world_->alive(entity); }
    Option<StableId> id(Entity entity) const { return world_->id(entity); }
    Option<Entity> find(StableId stable) const { return world_->find(stable); }

    /// Whether a derivation of the world keeps derived component `T`.
    template <typename T> bool derives() const {
        static_assert(reads<T>, "the access does not read this component");
        return world_->template derives<T>();
    }

    template <typename T> bool has(Entity entity) const {
        static_assert(reads<T>, "the access does not read this component");
        return world_->template has<T>(entity);
    }
    template <typename... Ts> bool hasAll(Entity entity) const { return (has<Ts>(entity) && ...); }

    template <typename T> ConstOptionRef<T> get(Entity entity) const {
        static_assert(reads<T>, "the access does not read this component");
        return world_->template get<T>(entity);
    }

    /// Calls `visit(entity, const Ts &...)` for every entity having all of `Ts`, as `World::each`, or, for a single
    /// trait, `visit(trait)` for every member, as `Trait::each`.
    template <typename... Ts, typename F> void each(F &&visit) const {
        if constexpr (sizeof...(Ts) == 1 && (std::is_base_of_v<TraitHandle, Ts> && ...)) {
            (requireTrait<Ts>(), ...);
            (Ts::each(*world_, std::forward<F>(visit)), ...);
        } else {
            static_assert((reads<Ts> && ...), "the access does not read this component");
            world_->template each<Ts...>(std::forward<F>(visit));
        }
    }

    template <typename Rel> const std::vector<Entity> &sources(Entity target) const {
        static_assert(reads<Rel>, "the access does not read this relation");
        return world_->template sources<Rel>(target);
    }

    /// See `World::changes`.
    template <typename T> Changes changes(ChangeCursor<T> &cursor) const {
        static_assert(reads<T>, "the access does not read this component");
        return world_->changes(cursor);
    }

    /// See `World::events`.
    template <typename T, typename F> usize events(EventCursor<T> &cursor, F &&visit) const {
        static_assert(detail::ReadsType<Events<T>, Reads<Rs...>>::value, "the access does not read these events");
        return world_->events(cursor, std::forward<F>(visit));
    }

    template <typename T> void publish(T event) const {
        static_assert(writes<Events<T>>, "the access does not publish these events");
        world_->publish(std::move(event));
    }

    template <typename Self> TraitChanges changes(TraitCursor<Self> &cursor) const {
        requireTrait<Self>();
        return world_->changes(cursor);
    }

    template <typename Self> Result<Self, std::string> cast(Entity entity) const {
        requireTrait<Self>();
        return Self::cast(*world_, entity);
    }

    template <typename Self> bool admits(Entity entity) const {
        requireTrait<Self>();
        return Self::admits(*world_, entity);
    }

    /// The entity's component, marked changed.
    template <typename T> OptionRef<T> write(Entity entity) const {
        static_assert(writes<T>, "the access does not write this component");
        return world_->template write<T>(entity);
    }

    /// Replaces the entity's component, marking it changed, or emplaces it.
    template <typename T> Result<Unit, std::string> set(Entity entity, T value) const {
        static_assert(writes<T>, "the access does not write this component");
        return world_->setRow(entity, std::move(value));
    }

    template <typename T> Result<Unit, std::string> emplace(Entity entity, T value) const {
        static_assert(writes<T>, "the access does not write this component");
        return world_->emplaceRow(entity, std::move(value));
    }

    /// Removes the entity's component if it has one.
    template <typename T> Result<Unit, std::string> remove(Entity entity) const {
        static_assert(writes<T>, "the access does not write this component");
        return world_->template removeRow<T>(entity);
    }

private:
    template <typename, typename> friend class Access;
    template <typename, typename, typename> friend class Derivation;

    struct Token {};
    Access(Token, World &world) : world_(&world) {}

    /// A trait reads its `const` components and writes the others.
    template <typename C> static constexpr bool coversEntry() {
        if constexpr (std::is_const_v<C>) {
            return reads<std::remove_const_t<C>>;
        } else {
            return writes<C>;
        }
    }
    template <typename... Cs> static constexpr bool covers(Reads<Cs...>) { return (coversEntry<Cs>() && ...); }
    template <typename... Cs> static constexpr bool readsAll(Reads<Cs...>) {
        return (reads<std::remove_const_t<Cs>> && ...);
    }
    template <typename... Cs> static constexpr bool writesAll(Writes<Cs...>) { return (writes<Cs> && ...); }

    template <typename Self> static constexpr void requireTrait() {
        static_assert(std::is_base_of_v<TraitHandle, Self>, "a trait derives from Trait");
        static_assert(covers(typename Self::AllReads{}),
                      "the access does not read every component the trait reads, or write every one it writes");
    }

    World *world_;
};

} // namespace vernon::world

#endif
