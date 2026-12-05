#ifndef VERNON_API_HOST_APP_H
#define VERNON_API_HOST_APP_H

#include "api/generated/vernon_engine_api.h"
#include "app/ui/ui.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <string>
#include <string_view>
#include <vector>

namespace vernon::api {

/// Sets the command line the `option_*` functions read, the program's arguments without its name: `--name value` or
/// `--name=value` sets the option `name`, and `--name` followed by no value sets it to "true". A later setting wins,
/// and anything else is ignored.
void setCommandLine(const std::vector<std::string> &arguments);

/// The value of the option `name` of the command line; none when it is not set.
Option<std::string> commandLineOption(std::string_view name);

/// What a Host system's run reaches besides its world, for the Engine API functions it calls: its view's builder and
/// the containers open in it, and the viewport input its world received since its previous run. Current on the
/// running thread for the run (`HostRunScope`).
struct HostRun {
    const world::World *world{nullptr};
    /// None for a system that is no view.
    ui::Ui *ui{nullptr};
    std::vector<ui::Ui::Scope> *open{nullptr};
    /// None for a system reading no viewport input.
    const std::vector<ui::ViewportInput> *inputs{nullptr};
};

/// Makes `run` current on this thread until destroyed.
class HostRunScope {
public:
    explicit HostRunScope(const HostRun &run);
    HostRunScope(const HostRunScope &) = delete;
    HostRunScope &operator=(const HostRunScope &) = delete;
    ~HostRunScope();

private:
    const HostRun *previous_;
};

/// The Host run current on this thread; null outside one.
const HostRun *currentHostRun();

/// The `Ui` handle of the current run's builder.
VernonEngineUi uiHandle(const HostRun &run);

/// The builder `ui` names: the current run's, which a handle kept past its run is not.
Result<const HostRun *, std::string> uiOf(VernonEngineUi ui);

/// The viewport input of `world` the current run read, the elements keyed `viewport` only, oldest first. Fails outside
/// the run of a Host system reading it on `world`.
Result<std::vector<const ui::ViewportInput *>, std::string> viewportInputs(const world::World &world,
                                                                           std::string_view viewport);

/// Destroys every object the Engine API's handles name but applications, as destroying each handle would: animators
/// and terrains, then the viewports and worlds they act on. Host code keeps handles as plain values, which own nothing,
/// so a Host app's launcher does this once its `main` returned, and its applications are gone.
Result<Unit, std::string> destroyApiObjects();

/// The engine's last error, when it changed since `before`, appended to "<what> failed with status <status>".
std::string hostFailure(std::string_view what, int32_t status, const std::string &before);

/// The engine's last error.
std::string lastEngineError();

} // namespace vernon::api

#endif
