#ifndef VERNON_WORLD_DERIVATION_H
#define VERNON_WORLD_DERIVATION_H

#include "world/access.h"
#include "world/world.h"

#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace vernon::world {

/// Keeps the derived components `Writes` current from the components `Reads`, replacing a system that would have to be
/// scheduled before every reader. `Self::update(Context &)` brings the outputs up to date with every change to the
/// inputs since its previous update, reading them through cursors its constructor, which takes the world, opens. Its
/// context reads only the inputs and the outputs, so every component an update depends on is one whose change makes
/// the derivation stale. The world calls it when a read of an output, or the start of an iteration or destroy, finds an
/// input changed since; an input may be another derivation's output, which refreshes first.
template <typename Self, typename R, typename W> class Derivation;

template <typename Self, typename... Is, typename... Os>
class Derivation<Self, Reads<Is...>, Writes<Os...>> : public DerivationBase {
    static_assert((is_derived_v<Os> && ...), "a derivation's outputs are derived components");

public:
    using Context = Access<Reads<Is...>, Writes<Os...>>;
    using Derives = Writes<Os...>;

private:
    bool stale(const World &world, u64 refreshed) const override {
        (world.template current<std::remove_const_t<Is>>(), ...);
        return ((world.template modifiedAt<std::remove_const_t<Is>>() > refreshed) || ...);
    }

    void refresh(World &world) override {
        Context context(typename Context::Token{}, world);
        static_cast<Self &>(*this).update(context);
    }

    std::vector<std::string> inputs() const override { return detail::typeNames<Is...>(); }
    std::vector<std::string> outputs() const override { return detail::typeNames<Os...>(); }
};

namespace detail {

template <typename T> struct TypeTag {
    using type = T;
};

template <typename... Os, typename F> void forEachOutput(Writes<Os...>, F &&visit) { (visit(TypeTag<Os>{}), ...); }

} // namespace detail

template <typename D, typename... Args> D &World::addDerivation(Args &&...args) {
    static_assert(std::is_base_of_v<DerivationBase, D>, "a derivation derives from Derivation");
    auto created = std::make_unique<D>(*this, std::forward<Args>(args)...);
    D &derivation = *created;
    detail::forEachOutput(typename D::Derives{}, [&](auto tag) {
        using Output = typename decltype(tag)::type;
        if (!derivation_of_.emplace(detail::typeKey<Output>(), &derivation).second) {
            VERNON_PANIC("{} is already derived by another derivation", typeName<Output>());
        }
    });
    derivations_.push_back(std::move(created));
    return derivation;
}

} // namespace vernon::world

#endif
