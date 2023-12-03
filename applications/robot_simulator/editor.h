#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ui_system/application.h"

namespace Vernon {

enum RobotSimState { BaseState };
class Scene;

class RobotSim : public Application {
public:
    RobotSim();
    void sceneSetup();
    ~RobotSim();

private:
    bool cameraFocusMove(const Eigen::Vector2f &screen_pos);

    std::unique_ptr<Scene> scene;
    OpenGLWindow *window;
    FiniteStateMachine<RobotSimState> fsm;

    Eigen::Vector2f prev_cursor_pos;
    Eigen::Vector2f cur_cursor_pos;
};

} // namespace Vernon

#endif