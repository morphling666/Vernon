#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ui_system/application.h"
#include "arch/ui_system/view.h"
#include "editor/inspector.h"
#include "editor/transform_gizmo.h"
#include "editor/viewport.h"
#include "world/owned_by.h"
#include "world/schedule.h"
#include "world/world.h"

#include <string>

namespace vernon {
namespace robotics {
class Robot;
}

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

/// What the editor's view shows and its systems change, on the editor's own entity.
struct EditorState {
    GizmoOperation gizmo{GizmoOperation::Translate};
    /// While simulating the editor takes no edits, and the viewport's keys only stop the simulation.
    bool simulating{false};
};

/// The messages of the editor's view.
struct CreateShape {
    BasicObjectType type;
};
/// A model file to spawn, or a robot description to simulate.
struct OpenFile {
    std::string path;
};
struct SelectEntity {
    world::Entity entity;
};
struct SetGizmo {
    GizmoOperation operation;
};
/// The gizmo's drag of the selection.
struct GizmoDragged {
    GizmoDrag drag;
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

/// Applies the messages of the editor's view and the input of its viewport: it spawns shapes and models, edits and
/// selects entities, flies the camera, and starts and stops the simulation. It spawns, so it is structural.
class EditorSystem : public world::System<EditorSystem, world::Structural> {
public:
    EditorSystem(world::World &world, EditorViewport &viewport, world::Entity camera, world::Entity editor);
    Result<Unit, std::string> run(world::World &world, const world::Clock &clock);

private:
    Result<Unit, std::string> viewportInput(world::World &world, const ui::ViewportInput &input, f64 step);
    /// The entity drawn under the input's pointer.
    Result<Option<world::Entity>, std::string> entityAt(const ui::ViewportInput &input);

    EditorViewport &viewport_;
    world::Entity camera_;
    world::Entity editor_;
    world::EventCursor<ui::ViewportInput> inputs_;
    world::EventCursor<CreateShape> shapes_;
    world::EventCursor<OpenFile> files_;
    world::EventCursor<SelectEntity> selections_;
    world::EventCursor<SetGizmo> gizmos_;
    world::EventCursor<GizmoDragged> drags_;
    world::EventCursor<TransformEdited> edits_;
};

/// Steps the physics of its world while the editor simulates, and lets each robot react to the contacts first. It
/// loads the robot of an opened description. A robot's controller may reach any of the world, so it is structural.
class SimulationSystem : public world::System<SimulationSystem, world::Structural> {
public:
    static constexpr world::Phase phase = world::Phase::Fixed;

    SimulationSystem(world::World &world, world::Entity editor);
    ~SimulationSystem() override;
    Result<Unit, std::string> run(world::World &world, const world::Clock &clock);

private:
    world::Entity editor_;
    world::EventCursor<OpenFile> files_;
    std::vector<std::unique_ptr<robotics::Robot>> robots_;
};

using EditorViewReads =
    world::Reads<const EditorState, const Selected, const world::Name, const world::OwnedBy, const ParentFromLocal,
                 const WorldFromLocal, const MeshRenderer, const MeshResource, const MaterialResource, const CameraLens,
                 const Sunlight, const physics::Joint, const physics::BodyInertia, const physics::Articulation>;

/// The editor's windows: the toolbar and its menus, the scene hierarchy, the asset browser, the selected entity's
/// properties, and the viewport with the gizmo of the selection.
class EditorView : public ui::View<EditorView, EditorViewReads> {
public:
    EditorView(world::World &world, ui::Host &host, const EditorViewport &viewport, world::Entity camera,
               world::Entity editor)
        : View(world, host), viewport_(viewport), camera_(camera), editor_(editor) {}
    Result<Unit, std::string> view(const Context &world, ui::Ui &ui);

private:
    void viewport(const Context &world, ui::Ui &ui, const EditorState &state,
                  const std::vector<world::Entity> &selected);

    const EditorViewport &viewport_;
    world::Entity camera_;
    world::Entity editor_;
};

class RobotSim : public Application {
public:
    explicit RobotSim(bool vsync = true);
    ~RobotSim() override;

private:
    world::World world_;
};

} // namespace vernon

#endif
