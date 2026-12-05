#include "gui.h"
#include "backends/runtime.h"
#include "env.h"
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "utils/log.h"

#include "ImGuizmo.h"

#include <SDL3/SDL.h>
#include <filesystem>

namespace vernon {

GUI::GUI(const GUIConfig &config)
    : main_window_(config.title, config.width, config.height, config.flags), config_(config) {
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
    // When viewports are enabled we tweak WindowRounding/WindowBg so platform windows can look identical to regular
    // ones.
    ImGuiStyle &style = ImGui::GetStyle();
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
        style.WindowRounding = 0.0f;
        style.Colors[ImGuiCol_WindowBg].w = 1.0f;
    }
    // Without a context ImGui's platform windows are plain SDL windows, which the UiRenderer gives device surfaces.
    if (main_window_.glContext() != nullptr) {
        ImGui_ImplSDL3_InitForOpenGL(main_window_.window(), main_window_.glContext());
    } else {
        ImGui_ImplSDL3_InitForOther(main_window_.window());
    }
#ifdef VERNON_IMGUI_FONT_PATH
    if (std::filesystem::exists(VERNON_IMGUI_FONT_PATH)) {
        io.Fonts->AddFontFromFileTTF(VERNON_IMGUI_FONT_PATH, 16.0f);
    }
#endif
    // The renderer loads its Program through the application's AssetService.
    auto renderer = UiRenderer::install(main_window_.window(), main_window_.glContext(), config_.vsync);
    if (!renderer) {
        VERNON_PANIC("Failed to install the UI renderer: {}", renderer.unwrap_err());
    }
    renderer_ = std::move(renderer).unwrap();

#ifdef __EMSCRIPTEN__
    // For an Emscripten build we are disabling file-system access, so let's not attempt to do a fopen() of the
    // imgui.ini file. You may manually call LoadIniSettingsFromMemory() to load settings from your own storage.
    io.IniFilename = nullptr;
#else
    io.IniFilename = config_.ini_path.empty() ? nullptr : config_.ini_path.c_str();
#endif
    if (config_.save_rate > 0) {
        io.IniSavingRate = config_.save_rate;
    }
}

bool GUI::processEvent(const void *raw_event) {
    const auto *event = static_cast<const SDL_Event *>(raw_event);
    ImGui_ImplSDL3_ProcessEvent(event);
    if (event->type == SDL_EVENT_QUIT) {
        done_ = true;
    }
    if (event->type == SDL_EVENT_WINDOW_CLOSE_REQUESTED &&
        event->window.windowID == SDL_GetWindowID(main_window_.window())) {
        done_ = true;
    }
    return done_;
}

void GUI::beginFrame() {
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        processEvent(&event);
    }
    frame_started_ = false;
    // The window surface presents nothing to a window these flags name (WindowSurface::acquire), so no present paces
    // the loop.
    if ((SDL_GetWindowFlags(main_window_.window()) &
         (SDL_WINDOW_HIDDEN | SDL_WINDOW_MINIMIZED | SDL_WINDOW_OCCLUDED)) != 0) {
        SDL_Delay(10);
        return;
    }

    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();
    ImGuizmo::BeginFrame();
    Option<u32> dock_space;
    if (config_.dock_space) {
        dock_space = ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);
    }
    frame_started_ = true;

    const auto now = std::chrono::high_resolution_clock::now();
    if (last_frame_) {
        fps_ = static_cast<long long>(std::chrono::seconds(1) / (now - *last_frame_));
    }
    last_frame_ = now;
    host_.beginFrame(dock_space, static_cast<f64>(fps_));
}

void GUI::endFrame() {
    if (host_.framed()) {
        host_.endFrame();
    }
    ImGuiIO &io = ImGui::GetIO();
    dpi_.x() = io.DisplayFramebufferScale.x;
    dpi_.y() = io.DisplayFramebufferScale.y;
    // ImGui asserts that platform windows update at most once per frame, so a skipped frame updates and draws none.
    if (frame_started_) {
        ImGui::Render();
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

GUI::~GUI() {
    host_ = ui::Host();
    renderer_.reset();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();
}

} // namespace vernon
