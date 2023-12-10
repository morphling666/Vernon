#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ecs/entity_manager.h"
#include "arch/ui_system/application.h"
namespace Vernon {
namespace PhysicsEngine {
class PhysicsSimulator;
}
namespace Robotics {
class Robot;
}
enum RobotSimState { BaseState };
class Scene;

class RobotSim : public Application {
public:
    RobotSim();
    void sceneSetup();
    void loadRobotDescriptionFile(const std::string &path);
    ~RobotSim();

private:
    void updateHierarchy();
    bool cameraFocusMove(const Eigen::Vector2f &screen_pos);
    bool sim_begin();
    bool sim_end();
    std::unique_ptr<Scene> scene;
    OpenGLWindow *window;
    WindowHandle treeview_handle;
    FiniteStateMachine<RobotSimState> fsm;
    std::function<void()> default_render;
    std::unique_ptr<PhysicsEngine::PhysicsSimulator> sim;
    std::vector<ECS::Entity> robots;
    float _time_step = 20.0f;
    float timestamp = 0;
    bool in_sim = false;
    Eigen::Vector2f prev_cursor_pos;
    Eigen::Vector2f cur_cursor_pos;
};

} // namespace Vernon

#endif