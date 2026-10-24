#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ui_system/application.h"
#include "arch/ui_system/menu_bar.h"
#include "arch/ui_system/tree_view.h"
#include "arch/ui_system/window.h"
#include "editor/editor_camera.h"
#include "editor/inspector.h"
#include "editor/transform_gizmo.h"
#include "editor/viewport.h"
#include "world/schedule.h"
#include "world/world.h"

namespace vernon {
namespace robotics {
class Robot;
}
enum RobotSimState { BaseState, InSimState };

enum class BasicObjectType {
    MeshPlane,
    MeshCube,
    MeshSphere,
    MeshCylinder,
    MeshCapsule,
    MeshCone,
    MeshArrow,
    MeshDoubleArrow,
    MeshTorus
};

/// Renders the editor viewport from `camera` once per frame, after the other systems have moved the world.
class ViewportSystem : public world::System<ViewportSystem, SceneViewport::Inputs> {
public:
    static constexpr world::Phase phase = world::Phase::Present;

    ViewportSystem(world::World &, std::unique_ptr<EditorViewport> viewport, world::Entity camera)
        : viewport_(std::move(viewport)), camera_(camera) {}
    EditorViewport &viewport() { return *viewport_; }
    Result<Unit, std::string> run(const Context &world, const world::Clock &);

private:
    std::unique_ptr<EditorViewport> viewport_;
    world::Entity camera_;
};

/// Steps the physics of its world and lets each robot react to the contacts first. A robot's controller may reach any
/// of the world, so the system is structural.
class SimulationSystem : public world::System<SimulationSystem, world::Structural> {
public:
    static constexpr world::Phase phase = world::Phase::Fixed;

    explicit SimulationSystem(world::World &);
    ~SimulationSystem() override;
    void addRobot(std::unique_ptr<robotics::Robot> robot);
    void simulatorBegin();
    void simulatorStop();
    Result<Unit, std::string> run(world::World &world, const world::Clock &clock);

private:
    bool start_{false};
    std::vector<std::unique_ptr<robotics::Robot>> robots_;
};

class RobotSim : public Application {
public:
    explicit RobotSim(bool vsync = true);
    /// \brief setup camera, light and viewport for the world
    void sceneSetup();
    /// \brief load .urdf, .sdf file to scene
    /// \param path: file path to load
    void loadRobotDescriptionFile(const std::string &path);

    /// Spawns the model file at `path` into the world.
    void loadModelFile(const std::string &path);

    /// \brief load project file to scene
    /// \param path: file path to load
    /// TODO: add vernon specific project description file, now we default use little dog
    void loadProject();

    /// \brief load basic geometry(Plane, Sphere, Cube, Cone, Cylinder, Curve, Arrow and DoubleArrow) to scene
    /// \param type: basic enum object type
    void createBasicGeometry(BasicObjectType type);

    ~RobotSim() override;

private:
    void inspect(world::Entity entity);
    void buildHierarchy(world::Entity entity, TreeNode *parent_node);
    void updateHierarchy();
    /// \brief base state handler
    RobotSimState mouseEventHandler(const MouseEvent &event);
    RobotSimState keyboardEventHandler(const KeyboardEvent &event);

    /// The entity drawn under `screen_pos`, a position in the viewport window.
    Option<world::Entity> entityAt(const Eigen::Vector2f &screen_pos);
    void selectEntity(const Eigen::Vector2f &screen_pos);
    void addToSelection(const Eigen::Vector2f &screen_pos);

    /// Flies the camera along `axis`, one of its own, at a rate proportional to its focus distance.
    void cameraFly(const Eigen::Vector3d &axis);
    void cameraTurn(const Eigen::Vector2f &screen_pos);
    void cameraDolly(const Eigen::Vector2f &delta);
    void cameraOrbit(const Eigen::Vector2f &screen_pos);
    EditorCamera camera();
    /// The viewport window's size, in the units of mouse positions.
    std::array<f64, 2> visualExtent() const;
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

    world::World world_;
    world::Entity camera_;

    EntityInspector inspector_;
    TransformGizmo gizmo_;

    Eigen::Vector2f prev_cursor_pos;
    Eigen::Vector2f cur_cursor_pos;
};

} // namespace vernon

#endif
