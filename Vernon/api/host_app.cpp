#include "api/host_app.h"

#include "api/generated/vernon_engine_api_impl.h"
#include "utils/format.hpp"

#include <map>
#include <mutex>

namespace vernon::api {
namespace {

struct CommandLine {
    std::mutex mutex;
    std::map<std::string, std::string, std::less<>> options;
};

CommandLine &commandLine() {
    static CommandLine line;
    return line;
}

thread_local const HostRun *current_run = nullptr;

} // namespace

void setCommandLine(const std::vector<std::string> &arguments) {
    std::map<std::string, std::string, std::less<>> options;
    for (usize index = 0; index < arguments.size(); ++index) {
        std::string_view argument = arguments[index];
        if (argument.size() <= 2 || argument.substr(0, 2) != "--") {
            continue;
        }
        argument.remove_prefix(2);
        if (const usize equals = argument.find('='); equals != std::string_view::npos) {
            options[std::string(argument.substr(0, equals))] = std::string(argument.substr(equals + 1));
        } else if (index + 1 < arguments.size() && arguments[index + 1].rfind("--", 0) != 0) {
            options[std::string(argument)] = arguments[++index];
        } else {
            options[std::string(argument)] = "true";
        }
    }
    CommandLine &line = commandLine();
    const std::lock_guard<std::mutex> lock(line.mutex);
    line.options = std::move(options);
}

Option<std::string> commandLineOption(std::string_view name) {
    CommandLine &line = commandLine();
    const std::lock_guard<std::mutex> lock(line.mutex);
    const auto found = line.options.find(name);
    return found == line.options.end() ? Option<std::string>() : Option<std::string>(found->second);
}

HostRunScope::HostRunScope(const HostRun &run) : previous_(current_run) { current_run = &run; }

HostRunScope::~HostRunScope() { current_run = previous_; }

const HostRun *currentHostRun() { return current_run; }

VernonEngineUi uiHandle(const HostRun &run) { return VernonEngineUi{reinterpret_cast<uintptr_t>(&run)}; }

Result<const HostRun *, std::string> uiOf(VernonEngineUi ui) {
    if (current_run == nullptr || current_run->ui == nullptr || ui.bits != reinterpret_cast<uintptr_t>(current_run)) {
        return Err(utils::format("Ui {} is not the builder of the running view; it lives only for its run", ui.bits));
    }
    return Ok(current_run);
}

Result<std::vector<const ui::ViewportInput *>, std::string> viewportInputs(const world::World &world,
                                                                           std::string_view viewport) {
    if (current_run == nullptr || current_run->inputs == nullptr) {
        return Err(std::string("viewport input is read only in the run of a Host system reading it"));
    }
    if (current_run->world != &world) {
        return Err(std::string("viewport input is read only on the world its system runs on"));
    }
    std::vector<const ui::ViewportInput *> inputs;
    for (const ui::ViewportInput &input : *current_run->inputs) {
        if (input.key == viewport) {
            inputs.push_back(&input);
        }
    }
    return Ok(std::move(inputs));
}

Result<Unit, std::string> destroyApiObjects() {
    std::string failures;
    const auto destroy = [&failures](const char *what, vh::Status status) {
        if (!status.ok()) {
            failures +=
                utils::format("{}destroying the {}: {}", failures.empty() ? "" : "; ", what, status.error().message);
        }
    };
    // An animator poses its world's skeletons and a terrain owns its world's tiles, so both go before the worlds.
    destroy("animators", impl::handles::destroy_all<VernonEngineAnimator>());
    destroy("terrains", impl::handles::destroy_all<VernonEngineTerrain>());
    destroy("viewports", impl::handles::destroy_all<VernonEngineViewport>());
    destroy("worlds", impl::handles::destroy_all<VernonEngineWorld>());
    if (!failures.empty()) {
        return Err(std::move(failures));
    }
    return Ok(unit);
}

std::string lastEngineError() {
    const u64 size = vernon_engine_v0_last_error(nullptr, 0);
    std::string message(size + 1, '\0');
    vernon_engine_v0_last_error(message.data(), message.size());
    message.resize(size);
    return message;
}

std::string hostFailure(std::string_view what, int32_t status, const std::string &before) {
    std::string message = utils::format("{} failed with status {}", what, status);
    // A message left from an earlier failure is not this one's.
    if (std::string after = lastEngineError(); after != before && !after.empty()) {
        message += ": " + after;
    }
    return message;
}

} // namespace vernon::api
