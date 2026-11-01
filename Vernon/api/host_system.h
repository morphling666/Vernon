#ifndef VERNON_API_HOST_SYSTEM_H
#define VERNON_API_HOST_SYSTEM_H

#include "api/generated/vernon_engine_api.h"
#include "api/host_app.h"
#include "app/ui/application.h"
#include "app/ui/ui.h"
#include "utils/result.hpp"
#include "vernon_host/bindgen.hpp"
#include "world/schedule.h"

#include <memory>
#include <string>

namespace vernon::api {

/// A new instance of the Host class `type`, its fields initialized. Fails, naming the class, when its `init` does.
Result<vh::Instance, std::string> newHostInstance(const VhType &type);

/// A `@vd.host` class instance run as a system (world/design.md, "A Host system"), through its class's table only: a
/// linked AOT object's, or in development the Python-mode table, whose methods are trampolines into the user's source.
/// A view, a present system whose `run` takes a `Ui` as well, draws into its application's window.
class HostSystem : public world::SystemBase {
public:
    /// `instance` as a system of `app` on `world`. Fails, naming the class, when it is no system class.
    static Result<std::unique_ptr<HostSystem>, std::string> create(Application &app, vh::Instance instance,
                                                                   world::World &world);
    ~HostSystem() override;

    world::SystemDeclaration declaration() const override { return declaration_; }
    const VhType &type() const { return instance_.type(); }
    /// The instance, laid out as `type()`, for tools reading it through the table.
    void *instance() const { return instance_.data(); }

private:
    /// `run`, reaching its world through `Reached`: the `VernonEngineWorld` of a structural system, or the
    /// `VernonEngineAccess` of any other.
    template <typename Reached> using Run = int32_t (*)(void *self, Reached reached, const VernonEngineClock *clock);
    template <typename Reached>
    using ViewRun = int32_t (*)(void *self, Reached reached, const VernonEngineClock *clock, VernonEngineUi ui);

    HostSystem(Application &app, vh::Instance instance, world::SystemDeclaration declaration, const void *run,
               bool view, VernonEngineWorld world);

    Result<Unit, std::string> execute(world::World *world, const world::Clock &clock) override;
    template <typename Reached> int32_t call(Reached reached, const VernonEngineClock &clock, const HostRun &run);

    Application &app_;
    vh::Instance instance_;
    world::SystemDeclaration declaration_;
    const void *run_;
    bool view_;
    VernonEngineWorld world_;
    /// The cursor over the world's viewport input, for a system reading it.
    Option<u32> inputs_;
    /// What a view draws into while its application has no window: a host never framed, so nothing shows.
    ui::Host windowless_;
};

/// Whether `type` is a Host system class: a class with `vernon_system` meta, its phase.
bool isHostSystem(const VhType &type);

/// The declaration of the Host system class `type`. Its phase, sets, orders and fixed step come from its `vd.meta`
/// (`vernon_system`, `sets`, `after`, `before`, `fixed_step`, `structural`); its reads and writes from the component
/// calls `run` can reach, so no hand-written list drifts from the code, and it reads the viewport input when `run`
/// reaches an input function. Fails, naming the class, when `run` is not `run(self, access: Access, clock: Clock) ->
/// None`, or a structural system's `run(self, world: World, clock: Clock) -> None` (a present system may take a `ui:
/// Ui` last), or reaches a call the declaration does not allow: a `write` call besides component accesses needs a
/// structural system, and an `io` call a present or structural one.
Result<world::SystemDeclaration, std::string> hostSystemDeclaration(const VhType &type);

} // namespace vernon::api

#endif
