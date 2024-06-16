#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ecs/entity_manager.h"
#include "arch/ui_system/application.h"
#include "scene/scene.h"

namespace Vernon {
namespace PhysicsEngine {
class PhysicsSimulator;
namespace Kinematics {
class Skeleton;
}
} // namespace PhysicsEngine
namespace Robotics {
class Robot;
}
enum RobotSimState { BaseState };

class RobotSim : public Application {
public:
    RobotSim();
    void sceneSetup();
    void loadRobotDescriptionFile(const std::string &path);
    void clearResource();
    ~RobotSim();

private:
    void recursiveBuildHierarchy(PhysicsEngine::Kinematics::Skeleton &skeleton, UIElementHandle parent_node,
                                 const std::string &link);
    void updateHierarchy();
    bool cameraPositionMove(Direction dir);
    bool cameraFocusMove(const Eigen::Vector2f &screen_pos);
    bool cameraViewScale(const Eigen::Vector2f &delta);
    bool sim_begin();
    bool sim_end();
    std::unique_ptr<Scene> scene;
    std::shared_ptr<Window> visual_window;
    UIElementHandle treeview_handle;
    UIElementHandle property_wd;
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