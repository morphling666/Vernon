#ifndef VERNON_GUI_H
#define VERNON_GUI_H

#include "app/ui/ui.h"
#include "app/ui/ui_renderer.h"
#include "app/ui/window.h"

#include <chrono>
#include <memory>
#include <string>

namespace vernon {

/// The main window an application opens.
struct GUIConfig {
    std::string title{"Vernon"};
    /// In the units of positions.
    int width{1280};
    int height{720};
    GUIDisplayFlags flags{Resizable};
    // .ini file path
    std::string ini_path;
    // saving rate
    float save_rate = -1;
    // whether the main window waits for the display's refresh to present
    bool vsync = true;
    /// A dock space over the main window, which windows docking by default go into.
    bool dock_space = false;
};

/// The main window, its ImGui context and renderer, and the host its views build into, on the process's graphics
/// device and assets, which outlive it. A frame opens in `beginFrame` and closes, drawn, in `endFrame`; the schedule
/// runs between them, so views draw into it.
class GUI {
public:
    explicit GUI(const GUIConfig &config);
    GUI(const GUI &) = delete;
    GUI &operator=(const GUI &) = delete;
    ~GUI();

    const MainWindow &mainWindow() const { return main_window_; }
    ui::Host &host() { return host_; }

    /// Pixels per unit of positions.
    const Eigen::Vector2f &dpi() const { return dpi_; }
    int width() const { return main_window_.width(); }
    int height() const { return main_window_.height(); }
    long long fps() const { return fps_; }

    bool shouldClose() const { return done_; }
    /// Passes an SDL event to ImGui; returns whether it closes the application.
    bool processEvent(const void *raw_event);
    /// Polls the window's events and opens a frame, unless the window is minimized.
    void beginFrame();
    /// Publishes the views' messages, then draws and presents the frame if one is open.
    void endFrame();
    /// `reader` receives the image of the next frame `endFrame` draws into `viewport`'s window, top row first.
    void captureNextFrame(ImGuiID viewport, UiRenderer::FrameReader reader) {
        renderer_->captureNextFrame(viewport, std::move(reader));
    }

private:
    // Destroyed last: the ImGui context and the renderer use its window.
    MainWindow main_window_;
    GUIConfig config_;
    std::unique_ptr<UiRenderer> renderer_;
    ui::Host host_;
    Eigen::Vector2f dpi_{Eigen::Vector2f::Ones()};
    Option<std::chrono::time_point<std::chrono::high_resolution_clock>> last_frame_;
    long long fps_{0};
    bool done_{false};
    /// The last `beginFrame` opened an ImGui frame, which it does not while the main window is minimized.
    bool frame_started_{false};
};

} // namespace vernon

#endif
