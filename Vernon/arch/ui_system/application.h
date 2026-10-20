#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "gui.h"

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

    template <typename T, typename... Args> T *addSystem(Args &&...args) {
        return system_graph_.addSystem<T>(std::forward<Args>(args)...);
    }

    void removeSystem(SystemBase *system);

    /// \brief destroy every system now, unlike removeSystem, which waits for the next update
    void removeAllSystems() { system_graph_.reset(); }

    void addDependency(SystemBase *depender, SystemBase *dependee);

    /// \brief see SystemGraph::setFixedFrameStep
    void setFixedFrameStep(Option<Duration> step) { system_graph_.setFixedFrameStep(step); }

    void update();

    void run();

    virtual ~Application();

private:
    SystemGraph system_graph_;
    std::unique_ptr<GUI> gui_;
};

} // namespace vernon

#endif