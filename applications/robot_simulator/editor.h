#ifndef EDITOR_H
#define EDITOR_H

#include "app/ui/application.h"
#include "app/ui/view.h"
#include "demo_scenes.h"
#include "editor/inspector.h"
#include "editor/transform_gizmo.h"
#include "editor/viewport.h"
#include "model/procedural_mesh.h"
#include "physics/ground_patch.h"
#include "physics/physics_system.h"
#include "robotics/locomotion/locomotion.h"
#include "terrain/landscape_terrain.h"
#include "terrain/terrain.h"
#include "world/owned_by.h"
#include "world/schedule.h"
#include "world/world.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon {
namespace robotics {
class Robot;
}

/// What the editor's view shows and its systems change, on the editor's own entity. The entity's `TimeControl` runs
/// the game clock while the editor simulates and pauses it while it edits; while simulating the editor takes no edits,
/// and the viewport's keys stop the simulation and command the walking robots: W/S forward and back, A/D left and
/// right, Q/E turn left and right, and 1-9, 0 and - choose the gait in `robotics::gait_kinds` order.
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
/// A scene file to open in place of the saved entities.
struct OpenFile {
    std::string path;
};
/// A mounted cooked prefab asset to place as a prefab instance (`PrefabInstance.asset`).
struct SpawnPrefab {
    std::string asset_id;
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
enum class DemoGround : u8 {
    /// A checker plane at height 0.
    Plane,
    /// The planet's terrain around the anchor its tiles were baked for, under the world's origin.
    Planet,
};
/// Spawns LittleDog walking by convex MPC at the origin on `ground`; on the planet it stands once the terrain has drawn
/// around the origin. The dog, its controller and its ground have no saved source, so all are transient.
struct OpenDemo {
    DemoGround ground{DemoGround::Plane};
};
/// Drops rigid bodies, particles and articulations on a checker plane (`spawnBodyDrop`), all transient.
struct OpenBodyDrop {};
/// Opens a builtin deformable's or continuum's scene (`demoScene`) on a transient checker plane, with a transient
/// LittleDog at the origin for the strip curtain and on the sand bed (`spawnSandDog`), and starts the simulation: a
/// continuum draws once the physics has stepped it, in its kinds' transient materials (`paintContinuumKinds`).
struct OpenDeformableDemo {
    DeformableDemo demo;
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

/// Runs each robot's controller every `step` seconds of game time, before the physics steps by as much. A robot
/// standing on a ground patch has the patch follow its center of mass first, logging each error that meets once until
/// the patch follows again. A robot's controller may reach any of the world, so it is structural.
class RobotControlSystem : public world::System<RobotControlSystem, world::Structural> {
public:
    static constexpr world::Phase phase = world::Phase::Fixed;
    using Before = world::Before<physics::PhysicsSystem>;
    /// Joint servos of small robots stay stable at a millisecond; the physics steps at the same rate.
    static constexpr f64 step = 0.001;

    explicit RobotControlSystem(world::World &);
    ~RobotControlSystem() override;
    /// Simulates `robot`, standing on `ground` when there is one.
    void add(std::unique_ptr<robotics::Robot> robot, std::unique_ptr<physics::GroundPatch> ground = nullptr);
    /// The simulated robots, in the order added.
    std::vector<robotics::Robot *> robots() const;
    Result<Unit, std::string> run(world::World &world, const world::Clock &clock);

private:
    struct Simulated {
        // A robot's controller may sample its ground, so the robot is declared after it to be destroyed first.
        std::unique_ptr<physics::GroundPatch> ground;
        std::unique_ptr<robotics::Robot> robot;
        std::string error;
    };

    std::vector<Simulated> simulated_;
};

/// Draws every entity's terrain component with the tiles the editor camera selects, through a `Terrain` it keeps per
/// entity until the entity or its component is gone. It logs each error a terrain meets once until the terrain draws
/// again. Terrains spawn their tiles, so it is structural.
class TerrainSystem : public world::System<TerrainSystem, world::Structural> {
public:
    TerrainSystem(world::World &, const EditorViewport &viewport, world::Entity camera)
        : viewport_(viewport), camera_(camera) {}
    Result<Unit, std::string> run(world::World &world, const world::Clock &);
    /// The height in `terrain`'s space of its terrain below its point (`east`, `north`); an error until the terrain
    /// has drawn.
    Result<f64, std::string> groundHeight(world::Entity terrain, f64 east, f64 north) const;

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
    // A terrain it spawns draws on the same frame.
    using Before = world::Before<TerrainSystem>;

    EditorSystem(world::World &world, EditorViewport &viewport, RobotControlSystem &control,
                 const TerrainSystem &terrains, world::Entity camera, world::Entity editor);
    Result<Unit, std::string> run(world::World &world, const world::Clock &clock);

private:
    void open(world::World &world, const std::string &path);
    void spawnPrefab(world::World &world, const std::string &asset_id);
    /// Writes the scene to `path`, a relative one under the project's directory, and makes it the scene's file.
    Result<Unit, std::string> save(world::World &world, const std::string &path);
    void setState(world::World &world, EditorState state);
    Result<Unit, std::string> viewportInput(world::World &world, const ui::ViewportInput &input, f64 real_step);
    /// Commands the simulated robots that take a `robotics::LocomotionCommand` by the keys `EditorState` lists.
    void command(world::World &world, const ui::ViewportInput &input);
    /// Moves the camera as far as the first simulated robot moved since the last follow.
    void follow(world::World &world);
    /// Spawns the demo's LittleDog standing at the origin on `ground`, simulated on `patch` when there is one, and
    /// looks at it.
    void spawnDemoDog(world::World &world, robotics::GroundHeight ground, std::unique_ptr<physics::GroundPatch> patch);
    /// Controls the spawned demo `dog`, simulated on `patch` when there is one, and looks at it.
    void addDemoDog(world::World &world, Result<std::unique_ptr<robotics::Quadruped>, std::string> dog,
                    std::unique_ptr<physics::GroundPatch> patch);
    /// Stands the demo's LittleDog on the planet `planet_demo_` once its terrain has drawn.
    void standOnPlanet(world::World &world);
    /// Draws each of `undrawn_continua_` the physics has stepped, and forgets those destroyed.
    void drawContinua(world::World &world);
    /// The entity drawn under the input's pointer.
    Result<Option<world::Entity>, std::string> entityAt(const ui::ViewportInput &input);

    EditorViewport &viewport_;
    RobotControlSystem &control_;
    const TerrainSystem &drawn_terrains_;
    world::Entity camera_;
    world::Entity editor_;
    world::EventCursor<ui::ViewportInput> inputs_;
    world::EventCursor<CreateShape> shapes_;
    world::EventCursor<CreateTerrain> terrains_;
    world::EventCursor<OpenFile> files_;
    world::EventCursor<SpawnPrefab> prefabs_;
    world::EventCursor<SaveScene> saves_;
    world::EventCursor<SaveSceneAs> saves_as_;
    world::EventCursor<SaveAsEdited> save_as_edits_;
    world::EventCursor<CloseSaveAs> save_as_closes_;
    world::EventCursor<OpenDemo> demos_;
    world::EventCursor<OpenBodyDrop> body_drops_;
    world::EventCursor<OpenDeformableDemo> deformable_demos_;
    world::EventCursor<SelectEntity> selections_;
    world::EventCursor<SetGizmo> gizmos_;
    world::EventCursor<GizmoDragged> drags_;
    world::EventCursor<TransformEdited> edits_;
    /// Where `follow` last found the followed robot's center of mass.
    Option<Eigen::Vector3d> followed_;
    /// The planet terrain the demo's LittleDog waits to stand on.
    Option<world::Entity> planet_demo_;
    /// The demos' continua the physics has not stepped yet, each with the materials of its kinds' slots.
    std::vector<std::pair<world::Entity, std::map<u32, world::Entity>>> undrawn_continua_;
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
    /// The editor's window, with its layout file and dock space, on the process's default device.
    static ApplicationConfig defaultConfig();

    explicit RobotSim(ApplicationConfig config = defaultConfig());
    ~RobotSim() override;

    /// Opens the scene file in the next update, as the Assets browser's Scenes section does.
    void open(std::string path) { world_.publish(OpenFile{std::move(path)}); }
    /// Spawns the mounted cooked prefab `asset_id` in the next update, as the Assets browser's Prefabs section does.
    void spawnPrefab(std::string asset_id) { world_.publish(SpawnPrefab{std::move(asset_id)}); }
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
