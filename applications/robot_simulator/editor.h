#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ecs/entity_manager.h"
#include "arch/ui_system/application.h"
#include "scene/scene.h"
#include "utils/tick.h"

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
    /// \brief load .urdf, .sdf file to scene
    /// \param path: file path to load
    void loadRobotDescriptionFile(const std::string &path);

    /// \brief load .gltf, .glb file to scene
    /// \param path: file path to load
    void loadSceneDescriptionFile(const std::string &path);

    /// \brief load .obj file to scene
    /// \param path: file path to load
    void loadObjectFile(const std::string &path);

    /// \brief load basic geometry(Plane, Sphere, Cube, Cone, Cylinder, Curve, Arrow and DoubleArrow) to scene
    /// \param type: basic enum object type
    void createBasicGeometry(Geometry::BasicObjectType type);

    void clearResource();
    ~RobotSim();

private:
    void recursiveBuildHierarchy(PhysicsEngine::Kinematics::Skeleton &skeleton, UIElementHandle parent_node,
                                 const std::string &link);
    void updateHierarchy();
    void cameraPositionMove(Direction dir);
    void cameraFocusMove(const Eigen::Vector2f &screen_pos);
    void cameraViewScale(const Eigen::Vector2f &delta);
    void cameraRotateByFocus(const Eigen::Vector2f &screen_pos);
    void sim_begin();
    void sim_end();
    std::unique_ptr<Scene> scene;
    Render::RenderContext context;
    Render::RenderGraph render_graph;
    std::shared_ptr<Window> visual_window;
    std::shared_ptr<PopupMenu> menu;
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
    std::chrono::time_point<std::chrono::high_resolution_clock> prev_timestamp;
    std::optional<std::chrono::time_point<std::chrono::high_resolution_clock>> cur_timestamp;
    std::string fps_str;
};

} // namespace Vernon

#endif