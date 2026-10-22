#ifndef VERNON_WORLD_VIEW_H
#define VERNON_WORLD_VIEW_H

#include "world/world.h"

#include <memory>
#include <type_traits>
#include <typeindex>
#include <utility>

namespace vernon::world {

template <typename... Ts> struct Inputs {};
template <typename... Ts> struct Outputs {};

/// What a view's `update` works through: it reads the whole world and writes only the view's outputs.
template <typename... Os> class ViewContext {
public:
    const World &world() const { return world_; }

    /// See `World::changes`.
    template <typename T> Changes changes(ChangeCursor<T> &cursor) { return world_.changes(cursor); }

    template <typename T> void set(Entity entity, T value) {
        static_assert((std::is_same_v<T, Os> || ...), "a view writes only its outputs");
        world_.setRow(entity, std::move(value)).expect("a view writes the outputs of living entities");
    }

    template <typename T> void remove(Entity entity) {
        static_assert((std::is_same_v<T, Os> || ...), "a view writes only its outputs");
        world_.template removeRow<T>(entity).expect("a view writes the outputs of living entities");
    }

private:
    template <typename Self, typename In, typename Out> friend class View;
    explicit ViewContext(World &world) : world_(world) {}

    World &world_;
};

/// Keeps the derived components `Outputs` current from the components `Inputs`, replacing a system that would have to
/// be scheduled before every reader. `Self::update(Context &)` brings the outputs up to date with every change to the
/// inputs since its previous update, reading them through cursors its constructor, which takes the world, opens. The
/// world calls it when a read of an output, or the start of an iteration or destroy, finds an input changed since; an
/// input may be another view's output, which refreshes first.
template <typename Self, typename In, typename Out> class View;

template <typename Self, typename... Is, typename... Os>
class View<Self, Inputs<Is...>, Outputs<Os...>> : public ViewBase {
    static_assert((is_derived_v<Os> && ...), "a view's outputs are derived components");

public:
    using Context = ViewContext<Os...>;
    using Derives = Outputs<Os...>;

private:
    bool stale(const World &world, u64 refreshed) const override {
        (world.template current<Is>(), ...);
        return ((world.template modifiedAt<Is>() > refreshed) || ...);
    }

    void refresh(World &world) override {
        Context context(world);
        static_cast<Self &>(*this).update(context);
    }
};

namespace detail {

template <typename T> struct TypeTag {
    using type = T;
};

template <typename... Os, typename F> void forEachOutput(Outputs<Os...>, F &&visit) { (visit(TypeTag<Os>{}), ...); }

} // namespace detail

template <typename V, typename... Args> V &World::addView(Args &&...args) {
    static_assert(std::is_base_of_v<ViewBase, V>, "a view derives from View");
    auto created = std::make_unique<V>(*this, std::forward<Args>(args)...);
    V &view = *created;
    detail::forEachOutput(typename V::Derives{}, [&](auto tag) {
        using Output = typename decltype(tag)::type;
        if (!view_of_.emplace(std::type_index(typeid(Output)), &view).second) {
            VERNON_PANIC("{} is already derived by another view", typeName<Output>());
        }
    });
    views_.push_back(std::move(created));
    return view;
}

} // namespace vernon::world

#endif
