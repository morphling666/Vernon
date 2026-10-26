#include "editor.h"
#include "editor/editor_camera.h"
#include "editor/selection.h"
#include "env.h"
#include "geometry/surface_mesh/shapes.h"
#include "logger/logger.h"
#include "physics_engine/collision_detector.h"
#include "physics_engine/physics_components.h"
#include "physics_engine/simulation.h"
#include "quadruped/little_dog.h"
#include "robotics/robot.h"
#include "scene/frame_inputs.h"
#include "scene/imported_scene.h"
#include "scene/mesh_build.h"
#include "scene/model.h"
#include "scene/model_asset_providers.h"
#include "scene/render_proxies.h"
#include "scene/render_records.h"
#include "utils/format.hpp"
#include "world/transient.h"
#include <filesystem>
#include <memory>
#include <utility>
#include <vector>

namespace vernon {
namespace {

// The viewport's size until its window reports one.
constexpr std::array<u32, 2> initial_viewport_extent{1280, 720};

const std::string robot_description_suffix = ".urdf";

MaterialRef checkerTileMaterial() {
    ImportedMaterial material{"checker tile", render::material::phongLitMaterial(), {}};
    material.maps.base_color = ImportedTexture::file(vernon_base_dir + "assets/tests/models/gltf/cube/checker.png",
                                                     render::TextureContent::Color);
    return std::make_shared<const render::material::MaterialInstance>(
        buildMaterial(material).expect("the checker tile builds"));
}

/// A static 10 m checker-tiled ground whose top faces +z at `height`.
void spawnGround(world::World &world, f64 height) {
    const world::Entity ground = spawnPart(world, "ground", world::Entity{}, utils::RigidTransform<f64, 3>{});
    world
        .set(ground, physics::Collider{geometry::Box3f(Eigen::Vector3f(10, 10, 4),
                                                       Eigen::Vector3f(0, 0, static_cast<f32>(height) - 2.0F)),
                                       {}})
        .expect("the ground is alive");
    const auto plane_pose =
        utils::RigidTransform<f64, 3>::from(
            utils::Rotation<f64, 3>::from(Eigen::AngleAxisd(EIGEN_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix())
                .expect("a quarter turn is a rotation"),
            Eigen::Vector3d(0, 0, height))
            .expect("the plane pose is finite");
    const world::Entity plane = spawnPart(world, "plane", ground, plane_pose);
    const Mesh mesh =
        Mesh::spawn(world, "plane", plane, buildGeometry(geometry::planeMesh(10.0F, 10.0F)).expect("shapes build"))
            .expect("the plane is alive");
    const Material material =
        Material::spawn(world, "checker tile", plane, checkerTileMaterial()).expect("the plane is alive");
    world.set(plane, MeshRenderer{mesh.entity(), {{0, material.entity()}}}).expect("the plane is alive");
}

/// Spawns the model file at `path` into the world.
void loadModelFile(world::World &world, const std::string &path) {
    auto prefab = importModel(path);
    if (!prefab) {
        VLogging.getLogger("Editor").VError("cannot load {}: {}", path, prefab.unwrap_err());
        return;
    }
    if (auto spawned = spawn(world, *prefab.unwrap()); !spawned) {
        VLogging.getLogger("Editor").VError("cannot load {}: {}", path, spawned.unwrap_err());
    }
}

void createShape(world::World &world, BasicObjectType type) {
    geometry::SurfaceMesh shape;
    switch (type) {
    case BasicObjectType::MeshPlane:
        shape = geometry::planeMesh();
        break;
    case BasicObjectType::MeshSphere:
        shape = geometry::sphereMesh();
        break;
    case BasicObjectType::MeshCone:
        shape = geometry::coneMesh(0.2F);
        break;
    case BasicObjectType::MeshCube:
        shape = geometry::boxMesh();
        break;
    case BasicObjectType::MeshCylinder:
        shape = geometry::cylinderMesh();
        break;
    case BasicObjectType::MeshCapsule:
        shape = geometry::capsuleMesh(1.0F, 0.2F);
        break;
    case BasicObjectType::MeshArrow:
        shape = geometry::arrowMesh();
        break;
    case BasicObjectType::MeshDoubleArrow:
        shape = geometry::doubleArrowMesh();
        break;
    case BasicObjectType::MeshTorus:
        shape = geometry::torusMesh();
        break;
    }
    const world::Entity entity = spawnPart(world, "geometry", {}, utils::RigidTransform<f64, 3>{});
    const Mesh mesh = Mesh::spawn(world, "geometry", entity, buildGeometry(std::move(shape)).expect("shapes build"))
                          .expect("a new part is alive");
    world.set(entity, MeshRenderer{mesh.entity(), {}}).expect("a new part is alive");
}

bool isRobotDescription(const std::string &path) {
    return std::filesystem::path(path).extension().string() == robot_description_suffix;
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
    for (const world::Entity part : parts) {
        showHierarchy(world, ui, part);
    }
}

} // namespace

Result<Unit, std::string> ViewportSystem::run(const Context &world, const world::Clock &) {
    return viewport_->render(world, camera_);
}

EditorSystem::EditorSystem(world::World &world, EditorViewport &viewport, SimulationSystem &simulation,
                           world::Entity camera, world::Entity editor)
    : viewport_(viewport), simulation_(simulation), camera_(camera), editor_(editor),
      inputs_(world.eventCursor<ui::ViewportInput>()), shapes_(world.eventCursor<CreateShape>()),
      files_(world.eventCursor<OpenFile>()), selections_(world.eventCursor<SelectEntity>()),
      gizmos_(world.eventCursor<SetGizmo>()), drags_(world.eventCursor<GizmoDragged>()),
      edits_(world.eventCursor<TransformEdited>()) {}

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
    world.events(shapes_, [&](const CreateShape &shape) { createShape(world, shape.type); });
    world.events(files_, [&](const OpenFile &file) {
        // TODO: load the opened description; every description loads the little dog for now.
        if (isRobotDescription(file.path)) {
            simulation_.add(std::make_unique<LittleDog>(world));
            spawnGround(world, -0.146);
        } else {
            loadModelFile(world, file.path);
        }
    });
    world.events(selections_, [&](const SelectEntity &selected) { select(world, {selected.entity}); });
    world.events(gizmos_, [&](const SetGizmo &gizmo) {
        EditorState state = world.get<EditorState>(editor_).expect("the editor keeps its state").get();
        state.gizmo = gizmo.operation;
        world.set(editor_, state).expect("the editor is alive");
    });
    world.events(drags_, [&](const GizmoDragged &dragged) { dragEntities(world, selection(world), dragged.drag); });
    world.events(edits_, [&](const TransformEdited &edited) {
        if (auto written = setTransformFields(world, edited.entity, edited.fields); !written) {
            VLogging.getLogger("Editor").VWarning("{}", written.unwrap_err());
        }
    });
    return handled;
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

SimulationSystem::SimulationSystem(world::World &) {}

SimulationSystem::~SimulationSystem() = default;

void SimulationSystem::add(std::unique_ptr<robotics::Robot> robot) { robots_.push_back(std::move(robot)); }

Result<Unit, std::string> SimulationSystem::run(world::World &world, const world::Clock &clock) {
    auto contacts = physics::detectContacts(world);
    if (!contacts) {
        return Err("failed to detect contacts: " + contacts.unwrap_err());
    }
    for (auto &robot : robots_) {
        robot->update(contacts.unwrap());
    }
    return physics::simulate(world, contacts.unwrap(), clock.step.count());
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
                ui.menuItem("Open", "Ctrl+O", none);
                ui.menuItem("Save", "Ctrl+S", none);
                ui.menuItem("Save as", "", none);
            }
            {
                const ui::Ui::Scope edit = ui.menu("Edit");
            }
            {
                const ui::Ui::Scope view = ui.menu("View");
            }
            if (const ui::Ui::Scope help = ui.menu("Help")) {
                ui.menuItem("Version", "", none);
            }
        }
        for (const auto &[label, type] :
             {std::pair{"Cube", BasicObjectType::MeshCube}, std::pair{"Sphere", BasicObjectType::MeshSphere},
              std::pair{"Plane", BasicObjectType::MeshPlane}, std::pair{"Cylinder", BasicObjectType::MeshCylinder},
              std::pair{"Capsule", BasicObjectType::MeshCapsule}, std::pair{"Cone", BasicObjectType::MeshCone},
              std::pair{"Arrow", BasicObjectType::MeshArrow},
              std::pair{"DoubleArrow", BasicObjectType::MeshDoubleArrow},
              std::pair{"Torus", BasicObjectType::MeshTorus}}) {
            ui.button(label, label, CreateShape{type});
            ui.sameLine();
        }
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
        ui.fileBrowser("Browser", vernon_base_dir, {".obj", ".stl", ".gltf", ".glb", ".urdf", ".sdf"},
                       [](const std::filesystem::path &path) { return ui::Message(OpenFile{path.string()}); });
    }

    const std::vector<world::Entity> selected = selection(world);
    if (const ui::Ui::Scope property = ui.window("Property")) {
        if (!selected.empty()) {
            inspect(world, ui, selected.back());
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
    const Option<Eigen::AlignedBox2f> rect = ui.viewport("Visualizer", viewport_.display(), viewport_options);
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

RobotSim::RobotSim(bool vsync)
    : Application("Vernon", 1280, 720,
                  GUIConfig{Resizable, vernon_base_dir + "applications/robot_simulator/imgui.ini", -1, vsync, true}) {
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
    const world::Entity editor = world_.create();
    editor_ = editor;
    world_.set(editor, world::Transient{}).expect("the editor is alive");
    world_.set(editor, EditorState{}).expect("the editor is alive");
    world_.set(editor, world::TimeControl{1.0, true}).expect("the editor is alive");
    schedule().setTimeControl(world_, editor).expect("the editor is alive");

    auto viewport = EditorViewport::create(world_, initial_viewport_extent, "cubemaps/skybox");
    if (!viewport) {
        VERNON_PANIC("Failed to create the editor viewport: {}", viewport.unwrap_err());
    }
    EditorViewport &editor_viewport = schedule()
                                          .add<ViewportSystem>(world_, std::move(viewport).unwrap(), camera)
                                          .expect("the editor viewport reads views the world has")
                                          .get()
                                          .viewport();
    SimulationSystem &simulation = schedule().add<SimulationSystem>(world_).expect("the simulation is a barrier");
    schedule().add<EditorSystem>(world_, editor_viewport, simulation, camera, editor).expect("the editor is a barrier");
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
