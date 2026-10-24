#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "gui.h"
#include "macro.h"
#include "world/schedule.h"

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

    /// One frame: the schedule's run inside the GUI's frame; fails when a system does.
    Result<Unit, std::string> update();

    /// Updates until the application should close or an update fails.
    Result<Unit, std::string> run();

    virtual ~Application();

private:
    std::unique_ptr<GUI> gui_;
    world::Schedule schedule_;
    Option<Duration> fixed_frame_step_;
    Option<TimePoint> last_update_;
};

} // namespace vernon

#endif
