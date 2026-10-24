#ifndef VERNON_ARCH_UI_SYSTEM_VIEW_H
#define VERNON_ARCH_UI_SYSTEM_VIEW_H

#include "arch/ui_system/ui.h"
#include "world/schedule.h"

namespace vernon::ui {

/// A present system building UI from what it reads of its world: `Self` has
/// `Result<Unit, std::string> view(const Context &, Ui &)`. Its elements' messages reach its world after the run.
template <typename Self, typename R> class View : public world::System<Self, R> {
public:
    static constexpr world::Phase phase = world::Phase::Present;
    using Context = typename world::System<Self, R>::Context;

    Result<Unit, std::string> run(const Context &context, const world::Clock &) {
        Ui ui(host_, world_);
        return static_cast<Self &>(*this).view(context, ui);
    }

protected:
    View(world::World &world, Host &host) : world_(world), host_(host) {}

private:
    world::World &world_;
    Host &host_;
};

} // namespace vernon::ui

#endif
