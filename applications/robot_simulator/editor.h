#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ui_system/application.h"
#include "arch/ui_system/view.h"
#include "editor/inspector.h"
#include "editor/transform_gizmo.h"
#include "editor/viewport.h"
#include "scene/landscape_terrain.h"
#include "scene/procedural_mesh.h"
#include "scene/terrain.h"
#include "world/owned_by.h"
#include "world/schedule.h"
#include "world/world.h"

#include <memory>
#include <string>
#include <unordered_map>

namespace vernon {
namespace robotics {
class Robot;
}

/// What the editor's view shows and its systems change, on the editor's own entity. The entity's `TimeControl` runs
/// the game clock while the editor simulates and pauses it while it edits; while simulating the editor takes no edits,
/// and the viewport's keys only stop the simulation.
struct EditorState {
    GizmoOperation gizmo{GizmoOperation::Translate};
    /// Radians per second of the real clock the camera circles its focus by, whether or not the editor simulates.
    f64 orbit_speed{};
    /// The scene file Save writes, once the scene was opened from or saved to one.
    Option<std::string> scene_file;
    /// The path the Save as window edits, while it shows; a relative one is under the project's directory.
    Option<std::string> saving_as;
};

/// The messages of the editor's view.
struct CreateShape {
    ProceduralMesh mesh;
};
/// A landscape at the origin keeping its tiles in the `storage` folder.
struct CreateTerrain {
    std::string storage;
};
/// A model or URDF file to place as a prefab instance, or a scene file to open in place of the saved entities.
struct OpenFile {
    std::string path;
};
/// Writes the scene to its file, or asks for one as `SaveSceneAs` does.
struct SaveScene {};
/// Shows the Save as window.
struct SaveSceneAs {};
struct SaveAsEdited {
    std::string path;
};
/// Closes the Save as window, writing the scene to its path when `save`.
struct CloseSaveAs {
    bool save;
};
/// Spawns the walking LittleDog on a checker ground. Its controller and its ground's material have no saved source,
/// so both are transient.
struct OpenDemo {};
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

/// Steps the physics of its world on the game clock, and lets each robot react to the contacts first. A robot's
/// controller may reach any of the world, so it is structural.
class SimulationSystem : public world::System<SimulationSystem, world::Structural> {
public:
    static constexpr world::Phase phase = world::Phase::Fixed;

    explicit SimulationSystem(world::World &);
    ~SimulationSystem() override;
    void add(std::unique_ptr<robotics::Robot> robot);
    Result<Unit, std::string> run(world::World &world, const world::Clock &clock);

private:
    std::vector<std::unique_ptr<robotics::Robot>> robots_;
};

/// Draws every entity's terrain component with the tiles the editor camera selects, through a `Terrain` it keeps per
/// entity until the entity or its component is gone. It logs each error a terrain meets once until the terrain draws
/// again. Terrains spawn their tiles, so it is structural.
class TerrainSystem : public world::System<TerrainSystem, world::Structural> {
public:
    TerrainSystem(world::World &, const EditorViewport &viewport, world::Entity camera)
        : viewport_(viewport), camera_(camera) {}
    Result<Unit, std::string> run(world::World &world, const world::Clock &);

private:
    struct Drawn {
        std::unique_ptr<Terrain> terrain;
        std::string error;
    };

    const EditorViewport &viewport_;
    world::Entity camera_;
    std::unordered_map<world::Entity, Drawn> terrains_;
};

/// Applies the messages of the editor's view and the input of its viewport: it spawns shapes, terrains and prefab
/// instances, opens and saves scene files, spawns the demo robot into the simulation, edits and selects entities, flies
/// the camera on the real clock, and starts and stops the simulation. It spawns, so it is structural.
class EditorSystem : public world::System<EditorSystem, world::Structural> {
public:
    EditorSystem(world::World &world, EditorViewport &viewport, SimulationSystem &simulation, world::Entity camera,
                 world::Entity editor);
    Result<Unit, std::string> run(world::World &world, const world::Clock &clock);

private:
    void open(world::World &world, const std::string &path);
    /// Writes the scene to `path`, a relative one under the project's directory, and makes it the scene's file.
    Result<Unit, std::string> save(world::World &world, const std::string &path);
    void setState(world::World &world, EditorState state);
    Result<Unit, std::string> viewportInput(world::World &world, const ui::ViewportInput &input, f64 real_step);
    /// The entity drawn under the input's pointer.
    Result<Option<world::Entity>, std::string> entityAt(const ui::ViewportInput &input);

    EditorViewport &viewport_;
    SimulationSystem &simulation_;
    world::Entity camera_;
    world::Entity editor_;
    world::EventCursor<ui::ViewportInput> inputs_;
    world::EventCursor<CreateShape> shapes_;
    world::EventCursor<CreateTerrain> terrains_;
    world::EventCursor<OpenFile> files_;
    world::EventCursor<SaveScene> saves_;
    world::EventCursor<SaveSceneAs> saves_as_;
    world::EventCursor<SaveAsEdited> save_as_edits_;
    world::EventCursor<CloseSaveAs> save_as_closes_;
    world::EventCursor<OpenDemo> demos_;
    world::EventCursor<SelectEntity> selections_;
    world::EventCursor<SetGizmo> gizmos_;
    world::EventCursor<GizmoDragged> drags_;
    world::EventCursor<TransformEdited> edits_;
};

using EditorViewReads =
    world::Reads<const EditorState, const world::TimeControl, const Selected, const world::Name, const world::OwnedBy,
                 const ParentFromLocal, const WorldFromLocal, const MeshRenderer, const MeshResource,
                 const MaterialResource, const CameraLens, const Sunlight, const physics::Joint,
                 const physics::BodyInertia, const physics::Articulation>;

/// The editor's windows: the toolbar and its menus, the scene hierarchy, the asset browser, the selected entity's
/// properties, and the viewport with the gizmo of the selection.
class EditorView : public ui::View<EditorView, EditorViewReads> {
public:
    EditorView(world::World &world, ui::Host &host, const EditorViewport &viewport, world::Entity camera,
               world::Entity editor)
        : View(world, host), viewport_(viewport), camera_(camera), editor_(editor) {}
    Result<Unit, std::string> view(const Context &world, ui::Ui &ui);

private:
    void viewport(const Context &world, ui::Ui &ui, const EditorState &state, bool simulating,
                  const std::vector<world::Entity> &selected);

    const EditorViewport &viewport_;
    world::Entity camera_;
    world::Entity editor_;
};

class RobotSim : public Application {
public:
    explicit RobotSim(bool vsync = true);
    ~RobotSim() override;

    /// Opens the model, URDF or scene file in the next update, as the Assets browser does.
    void open(std::string path) { world_.publish(OpenFile{std::move(path)}); }
    /// Starts or stops the simulation from the next update, as Y and U do.
    void simulate(bool on);
    /// Circles the camera about its focus at `speed` radians per second of the real clock from the next update.
    void orbit(f64 speed);
    /// The edited world, into which the view publishes its messages.
    world::World &world() { return world_; }

private:
    world::World world_;
    world::Entity editor_;
};

} // namespace vernon

#endif
