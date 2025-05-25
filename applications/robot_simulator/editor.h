#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ui_system/application.h"
#include "render/pass/forward_shading.h"
#include "scene/scene.h"

namespace vernon {
namespace physics {
class PhysicsSimulator;
namespace kinematics {
class Skeleton;
}
} // namespace physics
namespace robotics {
class Robot;
}
enum RobotSimState { BaseState, InSimState };

class SimulationSystem;
class SceneSystem : public SystemBase {
public:
    SceneSystem();
    void fixedUpdate() override;
    void update() override;
    Scene *getScene() { return scene.get(); }

private:
    std::unique_ptr<Scene> scene;
    render::ShadowMapPass *shadow_pass{nullptr};
    render::ForwardPass *shading_pass{nullptr};
};

class SimulationSystem : public SystemBase {
public:
    SimulationSystem(Scene *scene);
    void setScene(Scene *scene) { scene_ = scene; }
    const std::unordered_map<std::string, robotics::Robot *> &robots() const { return robots_; }
    void loadRobotDescriptionFile(const std::string &path);
    void addRobot(robotics::Robot *robot);
    void simulatorBegin();
    void simulatorStop();
    void fixedUpdate() override;
    void update() override;

private:
    bool start_{false};
    std::unique_ptr<physics::PhysicsSimulator> sim_;
    std::unordered_map<std::string, robotics::Robot *> robots_;
    // std::unordered_map<std::string, std::shared_ptr<robotics::LinearQuadraticRegulator<physics::MultiBody>>>
    //     _controller;
    Scene *scene_{nullptr};
};

class RobotSim : public Application {
public:
    RobotSim();
    /// \brief setup camera, light and render pass for scene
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

    /// \brief load project file to scene
    /// \param path: file path to load
    /// TODO: add vernon specific project description file, now we default use little dog
    void loadProject();

    /// \brief load basic geometry(Plane, Sphere, Cube, Cone, Cylinder, Curve, Arrow and DoubleArrow) to scene
    /// \param type: basic enum object type
    void createBasicGeometry(BasicObjectType type);

    void clearResource();
    ~RobotSim();

private:
    void recursiveBuildHierarchy(physics::kinematics::Skeleton &skeleton, UIElementHandle parent_node,
                                 const std::string &link);
    void recursiveBuildHierarchy(const Object *obj, const std::shared_ptr<TreeNode> &parent_node);
    void updateHierarchy();
    /// \brief base state handler
    RobotSimState mouseEventHandler(const MouseEvent &event);
    RobotSimState keyboardEventHandler(const KeyboardEvent &event);

    void selectObject(const Eigen::Vector2f &screen_pos);
    void addToSelectObject(const Eigen::Vector2f &screen_pos);

    void cameraPositionMove(Direction dir);
    void cameraFocusMove(const Eigen::Vector2f &screen_pos);
    void cameraViewScale(const Eigen::Vector2f &delta);
    void cameraRotateByFocus(const Eigen::Vector2f &screen_pos);
    void openOptionMenu();
    void closeOptionMenu();
    void simulatorBegin();
    void simulatorEnd();

    std::shared_ptr<Window> visual_window;
    std::shared_ptr<PopupMenu> menu;
    // scene hierarchy tree
    std::shared_ptr<TreeView> treeview;

    FiniteStateMachine<RobotSimState> fsm;

    SceneSystem *scene_system;
    SimulationSystem *simulation_system;
    Scene *scene;

    Eigen::Vector2f prev_cursor_pos;
    Eigen::Vector2f cur_cursor_pos;

    std::unordered_set<Object *> selected_objects;
};

} // namespace vernon

#endif