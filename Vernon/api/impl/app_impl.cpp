#include "api/access.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "api/host_app.h"
#include "api/host_system.h"
#include "backends/backend.h"
#include "utils/format.hpp"

#include <chrono>
#include <cstdlib>

namespace vernon::api::impl {
namespace {

Result<ui::Ui *, std::string> builder(VernonEngineUi ui) {
    auto run = uiOf(ui);
    if (!run) {
        return Err(std::move(run).unwrap_err());
    }
    return Ok(run.unwrap()->ui);
}

/// The run's inputs keyed `viewport` of the world `access` reaches, oldest first.
Result<std::vector<const ui::ViewportInput *>, std::string> inputsOf(VernonEngineAccess access,
                                                                     std::string_view viewport) {
    auto world = accessedWorld(access);
    if (!world.ok()) {
        return Err(std::move(world.error().message));
    }
    return viewportInputs(world.value().get(), viewport);
}

/// The latest of the run's inputs keyed `viewport`; none without any.
Result<const ui::ViewportInput *, std::string> latest(VernonEngineAccess access, std::string_view viewport) {
    auto inputs = inputsOf(access, viewport);
    if (!inputs) {
        return Err(std::move(inputs).unwrap_err());
    }
    return Ok(inputs.unwrap().empty() ? nullptr : inputs.unwrap().back());
}

usize buttonIndex(VernonEngineMouseButton button) { return static_cast<usize>(button); }

/// The option `name` of the command line; none when it is not set.
Result<Option<std::string>, std::string> option(std::string_view name) {
    if (name.empty()) {
        return Err(std::string("an option has a name"));
    }
    return Ok(commandLineOption(name));
}

} // namespace

vh::Result<std::unique_ptr<Application>> application_create() {
    // Read before the window opens, which creates the device.
    if (const Option<std::string> device = commandLineOption("device")) {
        backend::DevicePreference preference = backend::devicePreference();
        if (*device == "opengl") {
            preference.backend = backend::DeviceBackend::OpenGL;
        } else if (*device == "opengl33") {
            preference.backend = backend::DeviceBackend::OpenGL;
            preference.max_version = backend::ApiVersion{3, 3};
        } else if (*device == "vulkan") {
            preference.backend = backend::DeviceBackend::Vulkan;
        } else if (*device == "directx") {
            preference.backend = backend::DeviceBackend::DirectX;
        } else if (*device == "metal") {
            preference.backend = backend::DeviceBackend::Metal;
        } else {
            return vh::fail(
                utils::format("--device {} names no device; use opengl, opengl33, vulkan, directx or metal", *device));
        }
        backend::setDevicePreference(preference);
    }
    auto app = std::make_unique<Application>();
    app->setFrameStats(static_cast<bool>(commandLineOption("frame-stats")));
    return app;
}

vh::Status application_destroy(std::unique_ptr<Application> app) {
    app->schedule().clear();
    vh::Status destroyed;
    // Viewports and terrains draw with the window's graphics runtime, which goes with it.
    if (app->getGUI() != nullptr) {
        vh::Status terrains = handles::destroy_all<VernonEngineTerrain>();
        vh::Status viewports = handles::destroy_all<VernonEngineViewport>();
        destroyed = terrains.ok() ? std::move(viewports) : std::move(terrains);
    }
    app.reset();
    return destroyed;
}

vh::Status application_update(Application &app) {
    if (auto updated = app.update(); !updated) {
        return vh::fail(std::move(updated).unwrap_err());
    }
    return {};
}

vh::Status application_run(Application &app) {
    if (app.getGUI() == nullptr) {
        return vh::fail("application_run: the application has no window to run until it closes");
    }
    if (auto ran = app.run(); !ran) {
        return vh::fail(std::move(ran).unwrap_err());
    }
    return {};
}

vh::Result<bool> application_should_close(const Application &app) { return app.shouldClose(); }

vh::Status application_set_frame_step(Application &app, double step) {
    if (!(step >= 0.0)) {
        return vh::fail(utils::format("application_set_frame_step: {} is no step", step));
    }
    app.setFixedFrameStep(
        step == 0.0 ? Option<Duration>()
                    : Option<Duration>(std::chrono::duration_cast<Duration>(std::chrono::duration<double>(step))));
    return {};
}

vh::Status application_open_window(Application &app, std::string_view title, uint32_t width, uint32_t height,
                                   bool vsync) {
    if (app.getGUI() != nullptr) {
        return vh::fail("application_open_window: the application has a window already");
    }
    GUIConfig config;
    config.dock_space = true;
    config.vsync = vsync;
    app.addGUI(std::string(title), static_cast<int>(width), static_cast<int>(height), config);
    return {};
}

vh::Status application_add_system(Application &app, world::World &world, vh::Instance system) {
    auto made = HostSystem::create(app, std::move(system), world);
    if (!made) {
        return vh::fail(std::move(made).unwrap_err());
    }
    if (auto added = app.schedule().add(std::move(made).unwrap(), &world); !added) {
        return vh::fail(std::move(added).unwrap_err());
    }
    return {};
}

vh::Result<std::string> option_str(std::string_view name, std::string_view fallback) {
    auto found = option(name);
    if (!found) {
        return vh::fail(std::move(found).unwrap_err());
    }
    return found.unwrap() ? *found.unwrap() : std::string(fallback);
}

vh::Result<double> option_f64(std::string_view name, double fallback) {
    auto found = option(name);
    if (!found) {
        return vh::fail(std::move(found).unwrap_err());
    }
    if (!found.unwrap()) {
        return fallback;
    }
    const std::string &text = *found.unwrap();
    char *end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (text.empty() || end != text.c_str() + text.size()) {
        return vh::fail(utils::format("option {}: {} is no number", name, text));
    }
    return value;
}

vh::Result<int32_t> option_i32(std::string_view name, int32_t fallback) {
    auto found = option(name);
    if (!found) {
        return vh::fail(std::move(found).unwrap_err());
    }
    if (!found.unwrap()) {
        return fallback;
    }
    const std::string &text = *found.unwrap();
    char *end = nullptr;
    const long long value = std::strtoll(text.c_str(), &end, 10);
    if (text.empty() || end != text.c_str() + text.size() || value < INT32_MIN || value > INT32_MAX) {
        return vh::fail(utils::format("option {}: {} is no i32", name, text));
    }
    return static_cast<int32_t>(value);
}

vh::Result<bool> option_flag(std::string_view name) {
    auto found = option(name);
    if (!found) {
        return vh::fail(std::move(found).unwrap_err());
    }
    return found.unwrap() && *found.unwrap() != "false" && *found.unwrap() != "0";
}

vh::Result<bool> ui_window(VernonEngineUi ui, std::string_view title, const VernonEngineWindowOptions &options) {
    auto run = uiOf(ui);
    if (!run) {
        return vh::fail(std::move(run).unwrap_err());
    }
    ui::WindowOptions shown;
    shown.title_bar = options.title_bar;
    shown.tab_bar = options.tab_bar;
    shown.scrollbar = options.scrollbar;
    shown.menu_bar = options.menu_bar;
    shown.dock = options.dock;
    std::vector<ui::Ui::Scope> &open = *run.unwrap()->open;
    open.push_back(run.unwrap()->ui->window(title, shown));
    return static_cast<bool>(open.back());
}

vh::Status ui_end(VernonEngineUi ui) {
    auto run = uiOf(ui);
    if (!run) {
        return vh::fail(std::move(run).unwrap_err());
    }
    std::vector<ui::Ui::Scope> &open = *run.unwrap()->open;
    if (open.empty()) {
        return vh::fail("ui_end: no container is open");
    }
    open.pop_back();
    return {};
}

vh::Status ui_text(VernonEngineUi ui, std::string_view text) {
    auto found = builder(ui);
    if (!found) {
        return vh::fail(std::move(found).unwrap_err());
    }
    found.unwrap()->text(text);
    return {};
}

vh::Status ui_viewport(VernonEngineUi ui, std::string_view key, SceneViewport &viewport, std::string_view overlay) {
    auto found = builder(ui);
    if (!found) {
        return vh::fail(std::move(found).unwrap_err());
    }
    ui::ViewportOptions options;
    options.overlay = std::string(overlay);
    static_cast<void>(found.unwrap()->viewport(key, viewport.display(), options));
    return {};
}

vh::Result<double> ui_fps(VernonEngineUi ui) {
    auto found = builder(ui);
    if (!found) {
        return vh::fail(std::move(found).unwrap_err());
    }
    return found.unwrap()->fps();
}

vh::Result<bool> input_key_held(VernonEngineAccess access, std::string_view viewport, VernonEngineKey key) {
    auto input = latest(access, viewport);
    if (!input) {
        return vh::fail(std::move(input).unwrap_err());
    }
    return input.unwrap() != nullptr && input.unwrap()->keyDown(static_cast<Key>(key));
}

vh::Result<bool> input_key_pressed(VernonEngineAccess access, std::string_view viewport, VernonEngineKey key) {
    auto inputs = inputsOf(access, viewport);
    if (!inputs) {
        return vh::fail(std::move(inputs).unwrap_err());
    }
    for (const ui::ViewportInput *input : inputs.unwrap()) {
        if (input->keyPressed(static_cast<Key>(key))) {
            return true;
        }
    }
    return false;
}

vh::Result<std::array<double, 2>> input_drag(VernonEngineAccess access, std::string_view viewport,
                                             VernonEngineMouseButton button) {
    auto inputs = inputsOf(access, viewport);
    if (!inputs) {
        return vh::fail(std::move(inputs).unwrap_err());
    }
    if (buttonIndex(button) >= 3) {
        return vh::fail(utils::format("input_drag: {} is no mouse button", static_cast<i32>(button)));
    }
    std::array<double, 2> drag{0.0, 0.0};
    for (const ui::ViewportInput *input : inputs.unwrap()) {
        // The press lands the pointer, which moved before the button went down.
        if (input->buttons_down[buttonIndex(button)] && !input->buttons_pressed[buttonIndex(button)]) {
            drag[0] += input->pointer_delta.x();
            drag[1] += input->pointer_delta.y();
        }
    }
    return drag;
}

vh::Result<std::array<double, 2>> input_wheel(VernonEngineAccess access, std::string_view viewport) {
    auto inputs = inputsOf(access, viewport);
    if (!inputs) {
        return vh::fail(std::move(inputs).unwrap_err());
    }
    std::array<double, 2> wheel{0.0, 0.0};
    for (const ui::ViewportInput *input : inputs.unwrap()) {
        wheel[0] += input->wheel.x();
        wheel[1] += input->wheel.y();
    }
    return wheel;
}

vh::Result<VernonEngineExtent> input_extent(VernonEngineAccess access, std::string_view viewport) {
    auto input = latest(access, viewport);
    if (!input) {
        return vh::fail(std::move(input).unwrap_err());
    }
    if (input.unwrap() == nullptr) {
        return VernonEngineExtent{0, 0};
    }
    const std::array<u32, 2> extent = input.unwrap()->extent();
    return VernonEngineExtent{extent[0], extent[1]};
}

} // namespace vernon::api::impl
