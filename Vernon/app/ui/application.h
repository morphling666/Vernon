#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "gui.h"
#include "macro.h"
#include "world/schedule.h"

#include <chrono>

namespace vernon {

class Application {
public:
    /// \brief no gui version
    Application() = default;
    DELETE_ALL(Application)

    Application(std::string name, int width, int height, const GUIConfig &config = GUIConfig());

    GUI &addGUI(std::string name, int width, int height, const GUIConfig &config = GUIConfig());

    GUI *getGUI() { return gui_.get(); }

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
    struct FrameStats {
        bool enabled{};
        u64 frames{};
        std::chrono::steady_clock::duration elapsed{};
        std::chrono::steady_clock::duration longest{};
        u64 waited{};
    };

    Result<Unit, std::string> frame();

    std::unique_ptr<GUI> gui_;
    world::Schedule schedule_;
    Option<Duration> fixed_frame_step_;
    Option<TimePoint> last_update_;
    FrameStats frame_stats_;
};

} // namespace vernon

#endif
