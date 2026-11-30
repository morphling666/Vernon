#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "backends/backend.h"
#include "gui.h"
#include "macro.h"
#include "world/schedule.h"

#include <chrono>
#include <memory>

namespace vernon {

struct ApplicationConfig {
    /// Starts from the process's default: the build's device, or a test row's (`test::selectTestDevice`).
    backend::DevicePreference device{backend::devicePreference()};
    /// None is headless; `openWindow` can still open one later.
    Option<GUIConfig> window;
    /// Advances every update by this step instead of the wall-clock time since the previous one.
    Option<Duration> fixed_frame_step;
    /// See `Application::setFrameStats`.
    bool frame_stats{false};
};

/// An application starts the process's graphics device, the one its config's device names (none for cpu or cuda;
/// `backend::Runtime`), then the asset service, whose textures and graphics Programs live on it, then its window, and
/// shuts them down in reverse. The CPU and CUDA devices are the process's, created on first use. A process runs one
/// application at a time.
class Application {
    class Services;

public:
    /// Keeps the application's devices: destroying the application through the Engine API fails while one lives, as
    /// physics worlds holding storages on them do.
    class DeviceHold {
    public:
        explicit DeviceHold(const Application &app) : token_(app.device_hold_token_) {}
        DeviceHold(DeviceHold &&) noexcept = default;
        DeviceHold(const DeviceHold &) = delete;
        DeviceHold &operator=(const DeviceHold &) = delete;
        DeviceHold &operator=(DeviceHold &&) = delete;
        ~DeviceHold() = default;

    private:
        // Shares the application's token instead of pointing at it, so a hold may end after the application.
        std::shared_ptr<const void> token_;
    };

    /// Panics when the devices, the assets or the window fail to start, so code that reports the failure, as the Engine
    /// API does, uses `create`.
    explicit Application(ApplicationConfig config);
    DELETE_ALL(Application)

    static Result<std::unique_ptr<Application>, std::string> create(ApplicationConfig config);

    /// Opens the window, which presents on the graphics device; fails without one, or with a window open.
    Result<GUI *, std::string> openWindow(const GUIConfig &config);

    GUI *getGUI() { return gui_.get(); }

    u32 deviceHolds() const { return static_cast<u32>(device_hold_token_.use_count() - 1); }

    [[nodiscard]] virtual bool shouldClose() const;

    /// The systems each update runs, inside the GUI's frame, so its views draw into it.
    world::Schedule &schedule() { return schedule_; }

    /// Advances every update by `step` instead of the wall-clock time since the previous one; `none` restores the wall
    /// clock.
    void setFixedFrameStep(Option<Duration> step) { fixed_frame_step_ = step; }

    /// Whether every `frame_stats_window` updates print to stderr their mean duration, the part of it the render
    /// graphs spent waiting for earlier frames to retire on the device, the rest (the host's own cost per frame), and
    /// the window's longest frame, which a hitch shows in while the mean hides it.
    void setFrameStats(bool enabled) { frame_stats_.enabled = enabled; }
    static constexpr u64 frame_stats_window = 300;

    /// One frame: the schedule's run inside the GUI's frame; fails when a system does.
    Result<Unit, std::string> update();

    /// Updates until the application should close or an update fails.
    Result<Unit, std::string> run();

    virtual ~Application();

private:
    class Services {
    public:
        static Result<Services, std::string> start(const backend::DevicePreference &device);
        static Services startOrPanic(const backend::DevicePreference &device);
        Services(Services &&other) noexcept : started_(std::exchange(other.started_, false)) {}
        Services(const Services &) = delete;
        Services &operator=(const Services &) = delete;
        Services &operator=(Services &&) = delete;
        ~Services();

    private:
        Services() = default;
        bool started_{false};
    };

    Application(Services services, const ApplicationConfig &config);

    struct FrameStats {
        bool enabled{};
        u64 frames{};
        std::chrono::steady_clock::duration elapsed{};
        std::chrono::steady_clock::duration longest{};
        u64 waited{};
    };

    Result<Unit, std::string> frame();

    // First, so that it is destroyed last: the window and the systems use the devices and assets.
    Services services_;
    std::unique_ptr<GUI> gui_;
    world::Schedule schedule_;
    Option<Duration> fixed_frame_step_;
    Option<TimePoint> last_update_;
    FrameStats frame_stats_;
    std::shared_ptr<const void> device_hold_token_{std::make_shared<char>()};
};

} // namespace vernon

#endif
