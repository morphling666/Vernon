#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ui_system/application.h"
#include "editor/module_lib.h"
#include "editor/transform_gizmo.h"
#include "editor/viewport.h"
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

/// Renders the editor viewport once per frame, after the systems it depends on have moved the scene.
class ViewportSystem : public SystemBase {
public:
    explicit ViewportSystem(std::unique_ptr<EditorViewport> viewport) : viewport_(std::move(viewport)) {}
    EditorViewport &viewport() { return *viewport_; }
    void update() override;

private:
    std::unique_ptr<EditorViewport> viewport_;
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
    explicit RobotSim(bool vsync = true);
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
    void createTreeNode(Window *parent, Primitive3f *prim);
    void recursiveBuildHierarchy(const Primitive3f *obj, TreeNode *parent_node);
    void updateHierarchy();
    /// \brief base state handler
    RobotSimState mouseEventHandler(const MouseEvent &event);
    RobotSimState keyboardEventHandler(const KeyboardEvent &event);

    /// The object drawn under `screen_pos`, a position in the viewport window.
    Option<Object *> objectAt(const Eigen::Vector2f &screen_pos);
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

    Window *visual_window_{nullptr};
    Window *property_window_{nullptr};
    PopupMenu *menu_{nullptr};
    // scene hierarchy tree
    TreeNode *heirarchy_root_{nullptr};

    FiniteStateMachine<RobotSimState> fsm_;

    ViewportSystem *viewport_system_{nullptr};
    SimulationSystem *simulation_system_{nullptr};

    Scene scene_;

    Inspector inspector_;
    TransformGizmo gizmo_;

    Eigen::Vector2f prev_cursor_pos;
    Eigen::Vector2f cur_cursor_pos;
};

} // namespace vernon

#endif