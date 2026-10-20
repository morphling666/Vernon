#include "gui.h"
#include "arch/asset_bootstrap.h"
#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "editor/module_lib.h"
#include "env.h"
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_internal.h"
#include "logger/logger.h"

#include "ImGuizmo.h"

#include <SDL3/SDL.h>

namespace vernon {

GUI::GUI(std::string name, int width, int height, const GUIConfig &config) : config_(config) {
    // root window which handle is -1, default as parent of all elements
    element_map_[-1] = std::make_unique<MainWindow>(std::move(name), width, height, config.flags);
    MainWindow *main_window = static_cast<MainWindow *>(element_map_[-1].get());
    main_window->attachGUI(this);
    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard; // Enable Keyboard Controls
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;  // Enable Gamepad Controls
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;     // Enable Docking
    io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;
    // Setup Dear ImGui style
    ImGui::StyleColorsDark();
    // ImGui::StyleColorsLight();
    // When viewports are enabled we tweak WindowRounding/WindowBg so platform windows can look identical to regular
    // ones.
    ImGuiStyle &style = ImGui::GetStyle();
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
        style.WindowRounding = 0.0f;
        style.Colors[ImGuiCol_WindowBg].w = 1.0f;
    }
    ImGui_ImplSDL3_InitForOpenGL(main_window->window(), main_window->glContext());
    io.Fonts->AddFontFromFileTTF((vernon_base_dir + "Vernon/external/imgui/misc/fonts/DroidSans.ttf").data(), 16.0f);
    auto asset_config = createEngineAssetConfig();
    if (!asset_config) {
        VERNON_PANIC("Failed to create engine asset config: {}", asset_config.unwrap_err());
    }
    auto assets_initialized = asset::AssetService::init(std::move(asset_config).unwrap());
    if (!assets_initialized) {
        VERNON_PANIC("Failed to initialize AssetService: {}", assets_initialized.unwrap_err());
    }
    // The renderer loads its Program through the AssetService.
    auto renderer = UiRenderer::install(main_window->window(), main_window->glContext(), config_.vsync);
    if (!renderer) {
        VERNON_PANIC("Failed to install the UI renderer: {}", renderer.unwrap_err());
    }
    renderer_ = std::move(renderer).unwrap();
    // load builtin module
    ModuleLib::instance().loadBuiltin();

    // build cursor here
    buildElement<MouseCursor>(40, 40);

#ifdef __EMSCRIPTEN__
    // For an Emscripten build we are disabling file-system access, so let's not attempt to do a fopen() of the
    // imgui.ini file. You may manually call LoadIniSettingsFromMemory() to load settings from your own storage.
    io.IniFilename = nullptr;
#else
    io.IniFilename = config_.ini_path.c_str();
#endif
    if (config_.save_rate > 0) {
        io.IniSavingRate = config_.save_rate;
    }
    graphics_initialized_ = true;
}

MouseCursor &GUI::getCursor() { return *(static_cast<MouseCursor *>(element_map_[0].get())); }

const MainWindow &GUI::mainWindow() const { return *static_cast<const MainWindow *>(element_map_.at(-1).get()); }

int GUI::width() const { return mainWindow().width(); }

int GUI::height() const { return mainWindow().height(); }

bool GUI::shouldClose() const { return done_; }

bool GUI::processEvent(const void *raw_event) {
    const auto *event = static_cast<const SDL_Event *>(raw_event);
    ImGui_ImplSDL3_ProcessEvent(event);
    if (event->type == SDL_EVENT_QUIT) {
        done_ = true;
    }
    if (event->type == SDL_EVENT_WINDOW_CLOSE_REQUESTED &&
        event->window.windowID == SDL_GetWindowID(mainWindow().window())) {
        done_ = true;
    }
    return done_;
}

void GUI::update() {
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        processEvent(&event);
    }
    frame_started_ = false;
    if (SDL_GetWindowFlags(mainWindow().window()) & SDL_WINDOW_MINIMIZED) {
        SDL_Delay(10);
        return;
    }

    // Start the Dear ImGui frame
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();
    ImGuizmo::BeginFrame();

    // each loop check closed element
    for (auto &handle : closed_elem_) {
        destroy(handle);
    }
    closed_elem_.clear();
    // start update ui elements
    update(mainWindow().handle());

    ImGui::Render();
    frame_started_ = true;

    bool first_time = !cur_timestamp.has_value();
    if (!first_time) {
        prev_timestamp = cur_timestamp.value();
    }
    cur_timestamp = std::chrono::high_resolution_clock::now();
    if (!first_time) {
        fps_ = (1s / (cur_timestamp.value() - prev_timestamp));
    }
}

void GUI::postUpdate() {
    ImGuiIO &io = ImGui::GetIO();
    dpi_.x() = io.DisplayFramebufferScale.x;
    dpi_.y() = io.DisplayFramebufferScale.y;
    // ImGui asserts that platform windows update at most once per frame, so a skipped frame updates and draws none.
    if (frame_started_) {
        // Creates and destroys the platform windows, and with them their surfaces, before any viewport draws.
        if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
            ImGui::UpdatePlatformWindows();
        }
        auto rendered = renderer_->render();
        if (!rendered) {
            VERNON_PANIC("Failed to draw the UI: {}", rendered.unwrap_err());
        }
    }
    backend::Runtime::flush();
}

void GUI::update(UIElementHandle cur_handle) {
    if (element_map_[cur_handle]->styleSheet().visible) {
        element_map_[cur_handle]->pushStyleSheet();
        if (element_map_[cur_handle]->begin()) {
            auto iter = children_map_.find(cur_handle);
            if (iter != children_map_.end()) {
                for (const auto &handle : iter->second) {
                    update(handle);
                }
            }
            element_map_[cur_handle]->end();
        }
        element_map_[cur_handle]->popStyleSheet();
    }
}

void GUI::pushClosedElement(UIElementHandle handle) {
    if (handle != -1) {
        // only close central managed elements
        closed_elem_.push_back(handle);
    }
}

void GUI::destroy(UIElementHandle cur_handle) {
    if (children_map_.count(cur_handle)) {
        std::list<UIElementHandle> children = children_map_[cur_handle];
        for (auto &handle : children) {
            destroy(handle);
        }
        // children_element[cur_handle].clear();
        children_map_.erase(cur_handle);
    }
    element_map_[cur_handle]->destroy();
    element_map_.erase(cur_handle);
    if (parent_map_.count(cur_handle)) {
        UIElementHandle hd = parent_map_[cur_handle];
        for (auto it = children_map_[hd].begin(); it != children_map_[hd].end(); ++it) {
            if (*it == cur_handle) {
                children_map_[hd].erase(it);
                break;
            }
        }
        parent_map_.erase(cur_handle);
    }
}

GUI::~GUI() { destroy(); }

void GUI::destroy() {
    if (window_destroyed_) {
        return;
    }
    // Cleanup
    // [If using SDL_MAIN_USE_CALLBACKS: all code below would likely be your SDL_AppQuit() function]
    if (graphics_initialized_) {
        renderer_.reset();
        asset::AssetService::destroy();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
        graphics_initialized_ = false;
    }
    destroy(mainWindow().handle());
    window_destroyed_ = true;
}

} // namespace vernon
