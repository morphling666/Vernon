#include "editor.h"
#include "api/prefab_instance.h"
#include "api/scene_file.h"
#include "asset/asset_service.h"
#include "backends/device_runtime.h"
#include "backends/runtime.h"
#include "demo_scenes.h"
#include "editor/editor_camera.h"
#include "editor/selection.h"
#include "env.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/deformable_mesh.h"
#include "model/import/imported_scene.h"
#include "model/mesh_build.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "physics/physics_components.h"
#include "robotics/locomotion/quadruped.h"
#include "robotics/robot.h"
#include "scene/camera.h"
#include "scene/render_proxies.h"
#include "scene/render_records.h"
#include "terrain/planet_terrain.h"
#include "utils/format.hpp"
#include "utils/log.h"
#include "world/transient.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <map>
#include <memory>
#include <utility>
#include <vector>

namespace vernon {
namespace {

// The viewport's size until its window reports one.
constexpr std::array<u32, 2> initial_viewport_extent{1280, 720};

const std::string scene_file_suffix = ".scene.json";
const std::string untitled_scene = "scenes/untitled.scene.json";

void createShape(world::World &world, const ProceduralMesh &shape) {
    const world::Entity entity = spawnPart(world, "geometry", {}, utils::RigidTransform<f64, 3>{});
    auto mesh = spawnProceduralMesh(world, "geometry", entity, shape);
    if (!mesh) {
        world.destroy(entity).expect("a new part is alive");
        VLogging.getLogger("Editor").VError("cannot create the shape: {}", mesh.unwrap_err());
        return;
    }
    world.set(entity, MeshRenderer{mesh.unwrap().entity(), {}}).expect("a new part is alive");
}

/// The robot app's prop catalog, which its baked tiles' labels name.
std::string robotProps() { return vernon_base_dir + "applications/robot/assets/placement/props.json"; }

void createTerrain(world::World &world, std::string storage) {
    const world::Entity entity = spawnPart(world, "terrain", {}, utils::RigidTransform<f64, 3>{});
    LandscapeTerrain terrain;
    terrain.storage = std::move(storage);
    terrain.props = robotProps();
    world.set(entity, std::move(terrain)).expect("a new part is alive");
}

/// A transient planet terrain at the origin around the anchor its baked tiles in `applications/robot/terrain_data` were
/// made for, so terrain space is world space.
world::Entity spawnPlanet(world::World &world) {
    const world::Entity entity = spawnPart(world, "planet", {}, utils::RigidTransform<f64, 3>{});
    world.set(entity, world::Transient{}).expect("a new part is alive");
    PlanetTerrain planet;
    planet.storage = vernon_base_dir + "applications/robot/terrain_data";
    planet.props = robotProps();
    planet.latitude = 31.185;
    planet.longitude = 121.63;
    world.set(entity, std::move(planet)).expect("a new part is alive");
    return entity;
}

bool isSceneFile(const std::string &path) {
    return path.size() > scene_file_suffix.size() &&
           path.compare(path.size() - scene_file_suffix.size(), scene_file_suffix.size(), scene_file_suffix) == 0;
}

/// Destroys what a scene file saves, the entities neither transient nor owned, with what they own.
void clearScene(world::World &world) {
    std::vector<world::Entity> saved;
    for (const world::Entity entity : world.entities()) {
        if (!world.has<world::Transient>(entity) && !world.has<world::OwnedBy>(entity)) {
            saved.push_back(entity);
        }
    }
    for (const world::Entity entity : saved) {
        if (world.alive(entity)) {
            world.destroy(entity).expect("a saved entity is alive");
        }
    }
}

/// A tree node per placed entity under `entity`, which is placed, through `world::OwnedBy`.
void showHierarchy(const EditorView::Context &world, ui::Ui &ui, world::Entity entity) {
    std::vector<world::Entity> parts;
    for (const world::Entity part : world.sources<world::OwnedBy>(entity)) {
        if (world.has<ParentFromLocal>(part)) {
            parts.push_back(part);
        }
    }
    const auto name = world.get<world::Name>(entity);
    ui::TreeOptions options;
    options.open = false;
    options.leaf = parts.empty();
    options.selected = world.has<Selected>(entity);
    options.clicked = ui::Message(SelectEntity{entity});
    const ui::Ui::Scope node =
        ui.tree(world::describe(entity), name ? name->get().value : world::describe(entity), options);
    // A collapsed node shows none of its parts, and a planet's tiles own thousands.
    if (!node) {
        return;
    }
    for (const world::Entity part : parts) {
        showHierarchy(world, ui, part);
    }
}

} // namespace

Result<Unit, std::string> ViewportSystem::run(const Context &world, const world::Clock &) {
    return viewport_->render(world, camera_);
}

Result<Unit, std::string> TerrainSystem::run(world::World &world, const world::Clock &) {
    for (auto drawn = terrains_.begin(); drawn != terrains_.end();) {
        if (world.alive(drawn->first) && holdsTerrain(world, drawn->first)) {
            ++drawn;
        } else {
            drawn = terrains_.erase(drawn);
        }
    }
    for (const world::Entity entity : terrainEntities(world)) {
        Drawn &drawn = terrains_[entity];
        Result<Unit, std::string> updated = Ok(unit);
        if (drawn.terrain == nullptr) {
            auto made = Terrain::create(world, entity);
            if (made) {
                drawn.terrain = std::move(made).unwrap();
            } else {
                updated = Err(std::move(made).unwrap_err());
            }
        }
        if (drawn.terrain != nullptr) {
            updated = drawn.terrain->update(camera_, viewport_.extent());
        }
        if (updated) {
            drawn.error.clear();
        } else if (updated.unwrap_err() != drawn.error) {
            drawn.error = updated.unwrap_err();
            VLogging.getLogger("Editor").VError("cannot draw the terrain of {}: {}", world::describe(entity),
                                                drawn.error);
        }
    }
    return Ok(unit);
}

Result<f64, std::string> TerrainSystem::groundHeight(world::Entity terrain, f64 east, f64 north) const {
    const auto drawn = terrains_.find(terrain);
    if (drawn == terrains_.end() || drawn->second.terrain == nullptr) {
        return Err(world::describe(terrain) + " draws no terrain");
    }
    return drawn->second.terrain->groundHeight(east, north);
}

EditorSystem::EditorSystem(world::World &world, EditorViewport &viewport, RobotControlSystem &control,
                           const TerrainSystem &terrains, world::Entity camera, world::Entity editor)
    : viewport_(viewport), control_(control), drawn_terrains_(terrains), camera_(camera), editor_(editor),
      inputs_(world.eventCursor<ui::ViewportInput>()), shapes_(world.eventCursor<CreateShape>()),
      terrains_(world.eventCursor<CreateTerrain>()), files_(world.eventCursor<OpenFile>()),
      prefabs_(world.eventCursor<SpawnPrefab>()), saves_(world.eventCursor<SaveScene>()),
      saves_as_(world.eventCursor<SaveSceneAs>()), save_as_edits_(world.eventCursor<SaveAsEdited>()),
      save_as_closes_(world.eventCursor<CloseSaveAs>()), demos_(world.eventCursor<OpenDemo>()),
      body_drops_(world.eventCursor<OpenBodyDrop>()), deformable_demos_(world.eventCursor<OpenDeformableDemo>()),
      selections_(world.eventCursor<SelectEntity>()), gizmos_(world.eventCursor<SetGizmo>()),
      drags_(world.eventCursor<GizmoDragged>()), edits_(world.eventCursor<TransformEdited>()) {}

Result<Unit, std::string> EditorSystem::run(world::World &world, const world::Clock &clock) {
    if (const f64 speed = world.get<EditorState>(editor_).expect("the editor keeps its state").get().orbit_speed;
        speed != 0.0) {
        EditorCamera::cast(world, camera_)
            .expect("the editor camera stays one")
            .circle(speed * clock.real_step.count());
    }
    Result<Unit, std::string> handled = Ok(unit);
    world.events(inputs_, [&](const ui::ViewportInput &input) {
        if (handled) {
            handled = viewportInput(world, input, clock.real_step.count());
        }
    });
    world.events(shapes_, [&](const CreateShape &shape) { createShape(world, shape.mesh); });
    world.events(terrains_, [&](const CreateTerrain &terrain) { createTerrain(world, terrain.storage); });
    world.events(files_, [&](const OpenFile &file) { open(world, file.path); });
    world.events(prefabs_, [&](const SpawnPrefab &prefab) { spawnPrefab(world, prefab.asset_id); });
    world.events(saves_, [&](const SaveScene &) {
        EditorState state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
        if (!state.scene_file) {
            state.saving_as = untitled_scene;
            setState(world, std::move(state));
        } else if (auto saved = save(world, *state.scene_file); !saved) {
            VLogging.getLogger("Editor").VError("{}", saved.unwrap_err());
        }
    });
    world.events(saves_as_, [&](const SaveSceneAs &) {
        EditorState state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
        state.saving_as = state.scene_file.value_or(untitled_scene);
        setState(world, std::move(state));
    });
    world.events(save_as_edits_, [&](const SaveAsEdited &edited) {
        EditorState state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
        state.saving_as = edited.path;
        setState(world, std::move(state));
    });
    world.events(save_as_closes_, [&](const CloseSaveAs &closed) {
        EditorState state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
        if (!state.saving_as) {
            return;
        }
        if (closed.save) {
            // A failed save keeps the window, so the path can be corrected.
            if (auto saved = save(world, *state.saving_as); !saved) {
                VLogging.getLogger("Editor").VError("{}", saved.unwrap_err());
                return;
            }
            state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
        }
        state.saving_as = none;
        setState(world, std::move(state));
    });
    world.events(demos_, [&](const OpenDemo &demo) {
        if (demo.ground == DemoGround::Plane) {
            spawnGround(world, 0.0);
            spawnDemoDog(world, [](const Eigen::Vector2d &) { return 0.0; }, nullptr);
        } else {
            planet_demo_ = spawnPlanet(world);
        }
    });
    world.events(body_drops_, [&](const OpenBodyDrop &) {
        spawnGround(world, 0.0);
        spawnBodyDrop(world);
        EditorCamera::cast(world, camera_)
            .expect("the editor camera stays one")
            .look(Eigen::Vector3d(5.5, -6.5, 4.0), Eigen::Vector3d(0, 0, 0.3))
            .expect("the demo camera looks down at the drop");
    });
    world.events(deformable_demos_, [&](const OpenDeformableDemo &opened) {
        // Opening a scene clears the editor's, so it precedes the transient ground and dog.
        open(world, demoScene(opened.demo).generic_string());
        spawnGround(world, 0.0);
        if (opened.demo == DeformableDemo::StripCurtain) {
            spawnDemoDog(world, [](const Eigen::Vector2d &) { return 0.0; }, nullptr);
        } else if (opened.demo == DeformableDemo::SandBed) {
            addDemoDog(world, spawnSandDog(world), nullptr);
        }
        std::vector<world::Entity> continua;
        world.each<physics::Continuum>(
            [&](world::Entity entity, const physics::Continuum &) { continua.push_back(entity); });
        for (const world::Entity continuum : continua) {
            undrawn_continua_.emplace_back(continuum, paintContinuumKinds(world, continuum));
        }
        const DemoView view = demoView(opened.demo);
        EditorCamera::cast(world, camera_)
            .expect("the editor camera stays one")
            .look(view.eye, view.focus)
            .expect("the demo camera looks down at the deformable");
        world::TimeControl time = world.get<world::TimeControl>(editor_).expect("the editor keeps the time").get();
        time.paused = false;
        world.set(editor_, time).expect("the editor is alive");
    });
    standOnPlanet(world);
    drawContinua(world);
    world.events(selections_, [&](const SelectEntity &selected) { select(world, {selected.entity}); });
    world.events(gizmos_, [&](const SetGizmo &gizmo) {
        EditorState state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
        state.gizmo = gizmo.operation;
        setState(world, std::move(state));
    });
    world.events(drags_, [&](const GizmoDragged &dragged) { dragEntities(world, selection(world), dragged.drag); });
    world.events(edits_, [&](const TransformEdited &edited) {
        if (auto written = setTransformFields(world, edited.entity, edited.fields); !written) {
            VLogging.getLogger("Editor").VWarning("{}", written.unwrap_err());
        }
    });
    follow(world);
    return handled;
}

void EditorSystem::follow(world::World &world) {
    const std::vector<robotics::Robot *> robots = control_.robots();
    if (robots.empty()) {
        followed_ = none;
        return;
    }
    const Eigen::Vector3d at = robots.front()->centerOfMass();
    if (followed_) {
        EditorCamera::cast(world, camera_).expect("the editor camera stays one").shift(at - *followed_);
    }
    followed_ = at;
}

void EditorSystem::spawnDemoDog(world::World &world, robotics::GroundHeight ground,
                                std::unique_ptr<physics::GroundPatch> patch) {
    addDemoDog(
        world,
        robotics::Quadruped::spawn(world, robotics::littleDog(), Eigen::Vector2d::Zero(), 0.0, std::move(ground)),
        std::move(patch));
}

void EditorSystem::addDemoDog(world::World &world, Result<std::unique_ptr<robotics::Quadruped>, std::string> dog,
                              std::unique_ptr<physics::GroundPatch> patch) {
    if (!dog) {
        VLogging.getLogger("Editor").VError("cannot open the demo: {}", dog.unwrap_err());
        return;
    }
    world.set(dog.unwrap()->root(), world::Transient{}).expect("the robot is alive");
    if (patch != nullptr) {
        world.set(patch->entity(), world::Transient{}).expect("the ground patch is alive");
    }
    const Eigen::Vector3d at = dog.unwrap()->state().position;
    control_.add(std::move(dog).unwrap(), std::move(patch));
    EditorCamera::cast(world, camera_)
        .expect("the editor camera stays one")
        .look(at + Eigen::Vector3d(-0.6, -0.9, 0.33), at)
        .expect("the demo camera looks down at the dog");
    followed_ = none;
}

void EditorSystem::standOnPlanet(world::World &world) {
    if (!planet_demo_) {
        return;
    }
    const world::Entity planet = *planet_demo_;
    if (!world.alive(planet)) {
        planet_demo_ = none;
        return;
    }
    if (!drawn_terrains_.groundHeight(planet, 0.0, 0.0)) {
        return;
    }
    planet_demo_ = none;
    auto patch = physics::GroundPatch::spawn(
        world,
        [&terrains = drawn_terrains_, planet](const Eigen::Vector2d &point) {
            return terrains.groundHeight(planet, point.x(), point.y());
        },
        Eigen::Vector2d::Zero());
    if (!patch) {
        VLogging.getLogger("Editor").VError("cannot open the demo: {}", patch.unwrap_err());
        return;
    }
    const physics::GroundPatch *ground = patch.unwrap().get();
    spawnDemoDog(
        world, [ground](const Eigen::Vector2d &point) { return ground->height(point); }, std::move(patch).unwrap());
}

void EditorSystem::drawContinua(world::World &world) {
    std::vector<std::pair<world::Entity, std::map<u32, world::Entity>>> waiting_continua;
    for (auto &[continuum, materials] : undrawn_continua_) {
        if (!world.alive(continuum)) {
            continue;
        }
        if (!world.has<physics::ContinuumState>(continuum)) {
            waiting_continua.emplace_back(continuum, std::move(materials));
        } else if (auto mesh = drawContinuum(world, continuum, sand_point_radius, materials); !mesh) {
            VLogging.getLogger("Editor").VError("cannot draw the continuum: {}", mesh.unwrap_err());
        }
    }
    undrawn_continua_ = std::move(waiting_continua);
}

void EditorSystem::open(world::World &world, const std::string &path) {
    if (!isSceneFile(path)) {
        VLogging.getLogger("Editor").VError(
            "cannot open '{}': editor opens .scene.json scenes or spawns mounted .cooked.vprefab assets by AssetId",
            path);
        return;
    }
    clearScene(world);
    EditorState state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
    state.scene_file = none;
    if (auto read = api::readSceneFile(world, path); !read) {
        VLogging.getLogger("Editor").VError("{}", read.unwrap_err());
    } else {
        state.scene_file = path;
    }
    setState(world, std::move(state));
}

void EditorSystem::spawnPrefab(world::World &world, const std::string &asset_id) {
    if (auto spawned = api::spawnAssetInstance(world, asset::AssetId(asset_id), world::Entity{}); !spawned) {
        VLogging.getLogger("Editor").VError("cannot spawn prefab '{}': {}", asset_id, spawned.unwrap_err());
    }
}

Result<Unit, std::string> EditorSystem::save(world::World &world, const std::string &path) {
    std::filesystem::path file(path);
    if (file.is_relative()) {
        file = std::filesystem::path(vernon_base_dir) / file;
    }
    std::error_code error;
    std::filesystem::create_directories(file.parent_path(), error);
    if (error) {
        return Err(utils::format("cannot make the directory of {}: {}", file.string(), error.message()));
    }
    auto written = api::writeSceneFile(world, file);
    if (!written) {
        return written;
    }
    EditorState state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
    state.scene_file = file.lexically_normal().generic_string();
    setState(world, std::move(state));
    return Ok(unit);
}

void EditorSystem::setState(world::World &world, EditorState state) {
    world.set(editor_, std::move(state)).expect("the editor is alive");
}

Result<Unit, std::string> EditorSystem::viewportInput(world::World &world, const ui::ViewportInput &input,
                                                      f64 real_step) {
    if (input.extent() != viewport_.extent()) {
        if (auto resized = viewport_.resize(input.extent()); !resized) {
            return Err("failed to resize the editor viewport: " + resized.unwrap_err());
        }
    }
    world::TimeControl time = world.get<world::TimeControl>(editor_).expect("the editor keeps the time").get();
    if (!time.paused || input.keyPressed(Key_Y)) {
        if (input.keyPressed(Key_U) || input.keyPressed(Key_Y)) {
            time.paused = !input.keyPressed(Key_Y);
            world.set(editor_, time).expect("the editor is alive");
        }
        command(world, input);
        return Ok(unit);
    }

    const EditorCamera camera = EditorCamera::cast(world, camera_).expect("the editor camera stays one");
    const f64 focus = camera.rig().focus_distance;
    // The camera looks along its -z, with +y toward the image's top row.
    for (const auto &[key, axis] : {std::pair<Key, Eigen::Vector3d>{Key_W, {0, 0, -1}},
                                    {Key_S, {0, 0, 1}},
                                    {Key_A, {-1, 0, 0}},
                                    {Key_D, {1, 0, 0}},
                                    {Key_Q, {0, 1, 0}},
                                    {Key_E, {0, -1, 0}}}) {
        if (input.keyDown(key)) {
            camera.fly(axis * focus * real_step);
        }
    }

    if (input.pressed(LeftButton) && (input.modifiers == NoModifier || input.modifiers == ShiftModifier)) {
        auto hit = entityAt(input);
        if (!hit) {
            return Err(hit.unwrap_err());
        }
        if (input.modifiers == ShiftModifier) {
            if (hit.unwrap()) {
                addToSelection(world, *hit.unwrap());
            }
        } else {
            select(world, hit.unwrap() ? std::vector<world::Entity>{*hit.unwrap()} : std::vector<world::Entity>{});
        }
    }
    const Eigen::Vector2d to = input.pointer.cast<f64>();
    const Eigen::Vector2d from = (input.pointer - input.pointer_delta).cast<f64>();
    const std::array<f64, 2> extent{input.size.x(), input.size.y()};
    if (input.down(LeftButton) && !input.pressed(LeftButton) && input.modifiers == ControlModifier && from != to) {
        camera.turn(from, to, extent);
    }
    if (input.down(RightButton) && !input.pressed(RightButton) && input.modifiers == NoModifier && from != to) {
        camera.orbit(from, to, extent);
    }
    if (input.wheel.y() != 0.0F) {
        // A wheel notch moves a tenth of the way to the focus.
        camera.dolly(0.1 * input.wheel.y() * focus);
    }
    return Ok(unit);
}

void EditorSystem::command(world::World &world, const ui::ViewportInput &input) {
    constexpr f64 forward_speed = 0.4;
    constexpr f64 side_speed = 0.2;
    constexpr f64 turn_rate = 1.0;
    const auto axis = [&](Key positive, Key negative) {
        return (input.keyDown(positive) ? 1.0 : 0.0) - (input.keyDown(negative) ? 1.0 : 0.0);
    };
    const std::array<Key, robotics::gait_kinds.size()> gait_keys{Key_1, Key_2, Key_3, Key_4, Key_5,    Key_6,
                                                                 Key_7, Key_8, Key_9, Key_0, Key_Minus};
    for (const auto &robot : control_.robots()) {
        auto command = world.get<robotics::LocomotionCommand>(robot->root());
        if (!command) {
            continue;
        }
        robotics::LocomotionCommand next = command->get();
        next.velocity = Eigen::Vector2d(forward_speed * axis(Key_W, Key_S), side_speed * axis(Key_A, Key_D));
        next.yaw_rate = turn_rate * axis(Key_Q, Key_E);
        for (usize i = 0; i < gait_keys.size(); ++i) {
            if (input.keyPressed(gait_keys[i])) {
                next.gait = robotics::gait_kinds[i];
            }
        }
        world.set(robot->root(), next).expect("a simulated robot is alive");
    }
}

Result<Option<world::Entity>, std::string> EditorSystem::entityAt(const ui::ViewportInput &input) {
    const Eigen::Vector2f pixel = input.pointer.cwiseProduct(input.scale);
    const std::array<u32, 2> extent = viewport_.extent();
    if (pixel.x() < 0.0F || pixel.y() < 0.0F || pixel.x() >= static_cast<f32>(extent[0]) ||
        pixel.y() >= static_cast<f32>(extent[1])) {
        return Ok(Option<world::Entity>());
    }
    auto picked = viewport_.pick({static_cast<u32>(pixel.x()), static_cast<u32>(pixel.y())});
    if (!picked) {
        return Err("failed to pick in the editor viewport: " + picked.unwrap_err());
    }
    return picked;
}

RobotControlSystem::RobotControlSystem(world::World &) : System(Duration{step}) {}

RobotControlSystem::~RobotControlSystem() = default;

void RobotControlSystem::add(std::unique_ptr<robotics::Robot> robot, std::unique_ptr<physics::GroundPatch> ground) {
    simulated_.push_back({std::move(ground), std::move(robot), {}});
}

std::vector<robotics::Robot *> RobotControlSystem::robots() const {
    std::vector<robotics::Robot *> robots;
    robots.reserve(simulated_.size());
    for (const Simulated &simulated : simulated_) {
        robots.push_back(simulated.robot.get());
    }
    return robots;
}

Result<Unit, std::string> RobotControlSystem::run(world::World &, const world::Clock &clock) {
    for (Simulated &simulated : simulated_) {
        if (simulated.ground != nullptr) {
            auto followed = simulated.ground->follow(simulated.robot->centerOfMass().head<2>());
            if (followed) {
                simulated.error.clear();
            } else if (followed.unwrap_err() != simulated.error) {
                simulated.error = followed.unwrap_err();
                VLogging.getLogger("Editor").VWarning("the ground under a robot stays behind: {}", simulated.error);
            }
        }
        simulated.robot->update(clock.step.count());
    }
    return Ok(unit);
}

Result<Unit, std::string> EditorView::view(const Context &world, ui::Ui &ui) {
    const EditorState &state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
    const bool simulating = !world.get<world::TimeControl>(editor_).expect("the editor keeps the time").get().paused;

    ui::WindowOptions toolbar_options;
    toolbar_options.title_bar = false;
    toolbar_options.tab_bar = false;
    toolbar_options.scrollbar = false;
    toolbar_options.menu_bar = true;
    if (const ui::Ui::Scope toolbar = ui.window("ToolBar", toolbar_options)) {
        if (const ui::Ui::Scope menu_bar = ui.menuBar()) {
            if (const ui::Ui::Scope file = ui.menu("File")) {
                ui.menuItem("Save", "", ui::Message(SaveScene{}));
                ui.menuItem("Save as", "", ui::Message(SaveSceneAs{}));
            }
            {
                const ui::Ui::Scope edit = ui.menu("Edit");
            }
            {
                const ui::Ui::Scope view = ui.menu("View");
            }
            if (const ui::Ui::Scope demo = ui.menu("Demo")) {
                ui.menuItem("LittleDog", "", ui::Message(OpenDemo{DemoGround::Plane}));
                ui.menuItem("LittleDog on the planet", "", ui::Message(OpenDemo{DemoGround::Planet}));
                ui.menuItem("Falling bodies", "", ui::Message(OpenBodyDrop{}));
                if (const ui::Ui::Scope deformables = ui.menu("Deformables")) {
                    for (const auto &[label, demo] :
                         {std::pair{"Hammock", DeformableDemo::Hammock},
                          std::pair{"LittleDog through a strip curtain", DeformableDemo::StripCurtain},
                          std::pair{"Jelly cube", DeformableDemo::JellyCube}, std::pair{"Cable", DeformableDemo::Cable},
                          std::pair{"Curtain", DeformableDemo::Curtain},
                          std::pair{"LittleDog on sand", DeformableDemo::SandBed}}) {
                        ui.menuItem(label, "", ui::Message(OpenDeformableDemo{demo}));
                    }
                }
            }
            if (const ui::Ui::Scope help = ui.menu("Help")) {
                ui.menuItem("Version", "", none);
            }
        }
        for (const auto &[label, shape] :
             {std::pair{"Cube", proceduralMesh(MeshShape::Box)}, std::pair{"Sphere", proceduralMesh(MeshShape::Sphere)},
              std::pair{"Plane", proceduralMesh(MeshShape::Plane)},
              std::pair{"Cylinder", proceduralMesh(MeshShape::Cylinder)},
              std::pair{"Capsule", proceduralMesh(MeshShape::Capsule)},
              std::pair{"Cone", ProceduralMesh{MeshShape::Cone, {0.2F, 1.0F}}},
              std::pair{"Arrow", proceduralMesh(MeshShape::Arrow)},
              std::pair{"DoubleArrow", proceduralMesh(MeshShape::DoubleArrow)},
              std::pair{"Torus", proceduralMesh(MeshShape::Torus)}}) {
            ui.button(label, label, CreateShape{shape});
            ui.sameLine();
        }
        ui.button("Terrain", "Terrain", CreateTerrain{vernon_base_dir + "applications/robot/terrain_data"});
        ui.sameLine();
        for (const auto &[label, operation] :
             {std::pair{"Move", GizmoOperation::Translate}, std::pair{"Rotate", GizmoOperation::Rotate},
              std::pair{"Scale", GizmoOperation::Scale}}) {
            ui.button(label, label, SetGizmo{operation});
            ui.sameLine();
        }
        ui.text(simulating ? "simulating (U stops)" : "editing (Y simulates)");
    }

    ui::WindowOptions hierarchy_options;
    hierarchy_options.scrollbar = false;
    if (const ui::Ui::Scope hierarchy = ui.window("Scene Hierarchy", hierarchy_options)) {
        // Records are not placed, so the hierarchy shows the placed entities only.
        std::vector<world::Entity> roots;
        world.each<world::Name, ParentFromLocal>(
            [&](world::Entity entity, const world::Name &, const ParentFromLocal &) {
                if (!world.has<world::OwnedBy>(entity)) {
                    roots.push_back(entity);
                }
            });
        if (const ui::Ui::Scope root = ui.tree("Transform Tree", "Transform Tree")) {
            for (const world::Entity entity : roots) {
                showHierarchy(world, ui, entity);
            }
        }
    }

    if (const ui::Ui::Scope assets = ui.window("Assets")) {
        if (const ui::Ui::Scope prefabs = ui.tree("Prefabs", "Prefabs")) {
            if (auto provider = asset::AssetService::provider<PrefabAssetProvider>()) {
                const std::vector<asset::AssetId> ids = provider.unwrap().get().mountedIds();
                if (ids.empty()) {
                    ui.text("(no mounted prefabs)");
                } else {
                    std::map<std::string, std::vector<std::string>> groups;
                    for (const asset::AssetId &id : ids) {
                        const std::string &str = id.string();
                        const usize slash = str.find('/');
                        const std::string group = slash == std::string::npos ? "other" : str.substr(0, slash);
                        groups[group].push_back(str);
                    }
                    for (const auto &[group, entries] : groups) {
                        if (const ui::Ui::Scope folder = ui.tree("prefab_group/" + group, group)) {
                            for (const std::string &id : entries) {
                                ui.button("prefab/" + id, id, SpawnPrefab{id});
                            }
                        }
                    }
                }
            }
        }
        if (const ui::Ui::Scope scenes = ui.tree("Scenes", "Scenes")) {
            ui.fileBrowser("Browser", vernon_base_dir, {scene_file_suffix},
                           [](const std::filesystem::path &path) { return ui::Message(OpenFile{path.string()}); });
        }
    }

    const std::vector<world::Entity> selected = selection(world);
    if (const ui::Ui::Scope property = ui.window("Property")) {
        if (!selected.empty()) {
            inspect(world, ui, selected.back());
        }
    }

    if (state.saving_as) {
        if (const ui::Ui::Scope window = ui.window("Save Scene As")) {
            ui.inputText("path", "Path", *state.saving_as,
                         [](const std::string &path) { return ui::Message(SaveAsEdited{path}); });
            ui.button("save", "Save", CloseSaveAs{true});
            ui.sameLine();
            ui.button("cancel", "Cancel", CloseSaveAs{false});
        }
    }

    viewport(world, ui, state, simulating, selected);
    return Ok(unit);
}

void EditorView::viewport(const Context &world, ui::Ui &ui, const EditorState &state, bool simulating,
                          const std::vector<world::Entity> &selected) {
    ui::WindowOptions options;
    options.tab_bar = false;
    const ui::Ui::Scope window = ui.window("Visualizer", options);
    ui::ViewportOptions viewport_options;
    viewport_options.overlay = utils::format("fps: {:.0f}", ui.fps());
    viewport_options.pointer_taken = gizmoHoldsMouse();
    const Option<geometry::AxisAlignedBound2f> rect = ui.viewport("Visualizer", viewport_.display(), viewport_options);
    if (!rect || simulating || selected.empty()) {
        return;
    }
    const auto pivot = world.get<WorldFromLocal>(selected.back());
    if (!pivot) {
        return;
    }
    const auto [width, height] = viewport_.extent();
    const render::FrameView view =
        world.cast<Camera>(camera_).expect("the editor camera is placed").frameView(static_cast<f64>(width) / height);
    if (Option<GizmoDrag> drag = manipulateGizmo(state.gizmo, pivot->get().transform, view, *rect)) {
        ui.post(GizmoDragged{std::move(*drag)});
    }
}

ApplicationConfig RobotSim::defaultConfig() {
    GUIConfig window;
    window.ini_path = vernon_base_dir + "applications/robot_simulator/imgui.ini";
    window.dock_space = true;
    ApplicationConfig config;
    config.window = std::move(window);
    return config;
}

RobotSim::RobotSim(ApplicationConfig config) : Application(std::move(config)) {
    world_.addDerivation<TransformHierarchy>();
    world_.addDerivation<RenderProxies>();

    // The sun shines down and away from the camera.
    const world::Entity sun =
        spawnPart(world_, "sun", {},
                  Camera::lookAt(Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 1, -1), Eigen::Vector3d::UnitZ())
                      .expect("the sun's direction is not along up"));
    world_.set(sun, Sunlight{Eigen::Vector3f::Constant(0.5F)}).expect("the sun is alive");
    const world::Entity camera = EditorCamera::spawn(world_, "camera", Eigen::Vector3d(0, -6, 2),
                                                     Eigen::Vector3d(0, 0, 1), Eigen::Vector3d::UnitZ())
                                     .expect("the camera looks across up")
                                     .entity();
    world_.set(camera, world::Transient{}).expect("the camera is alive");
    const world::Entity editor = world_.create();
    editor_ = editor;
    world_.set(editor, world::Transient{}).expect("the editor is alive");
    world_.set(editor, EditorState{}).expect("the editor is alive");
    world_.set(editor, world::TimeControl{1.0, true}).expect("the editor is alive");
    schedule().setTimeControl(world_, editor).expect("the editor is alive");
    // Half a 60 Hz frame; a scene too heavy to simulate in real time then plays in slow motion at a steady frame rate.
    // The budget rather than a count of steps bounds a frame, so a slow frame's millisecond steps all run.
    schedule().setFixedBudget(Duration{0.008});
    schedule().setMaxFixedSteps(100);

    auto viewport = EditorViewport::create(world_, initial_viewport_extent, "cubemaps/skybox");
    if (!viewport) {
        VERNON_PANIC("Failed to create the editor viewport: {}", viewport.unwrap_err());
    }
    EditorViewport &editor_viewport = schedule()
                                          .add<ViewportSystem>(world_, std::move(viewport).unwrap(), camera)
                                          .expect("the editor viewport reads views the world has")
                                          .get()
                                          .viewport();
    physics::PhysicsOptions physics_options;
    // The deformables are cooked for these graphics backends alone.
    const backend::SharedDeviceRuntime graphics =
        backend::Runtime::initialized() ? backend::Runtime::graphicsDeviceRuntime() : nullptr;
    if (graphics != nullptr &&
        (graphics->backend() == VERNON_RUNTIME_VULKAN || graphics->backend() == VERNON_RUNTIME_DIRECTX12 ||
         graphics->backend() == VERNON_RUNTIME_METAL)) {
        physics_options.deformable_device = backend::DeviceRole::Graphics;
        physics_options.continuum_device = backend::DeviceRole::Graphics;
    }
    schedule()
        .add<physics::PhysicsSystem>(world_, std::move(physics_options), Duration{RobotControlSystem::step})
        .expect("the physics writes what nothing else does");
    schedule().add<DeformablePoses>(world_).expect("the deformables' poses write what nothing else does");
    RobotControlSystem &control = schedule().add<RobotControlSystem>(world_).expect("the robots' control is a barrier");
    const TerrainSystem &terrains =
        schedule().add<TerrainSystem>(world_, editor_viewport, camera).expect("the terrains are a barrier").get();
    schedule()
        .add<EditorSystem>(world_, editor_viewport, control, terrains, camera, editor)
        .expect("the editor is a barrier");
    schedule()
        .add<EditorView>(world_, getGUI()->host(), editor_viewport, camera, editor)
        .expect("the editor's view reads views the world has");
}

// The systems draw and simulate the world, so they must go before it does.
RobotSim::~RobotSim() { schedule().clear(); }

void RobotSim::simulate(bool on) {
    world::TimeControl time = world_.get<world::TimeControl>(editor_).expect("the editor keeps the time").get();
    time.paused = !on;
    world_.set(editor_, time).expect("the editor is alive");
}

void RobotSim::orbit(f64 speed) {
    EditorState state = world_.get<EditorState>(editor_).expect("the editor keeps its state").get();
    state.orbit_speed = speed;
    world_.set(editor_, state).expect("the editor is alive");
}

} // namespace vernon
