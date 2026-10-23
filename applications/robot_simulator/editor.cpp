#include "editor.h"
#include "arch/ui_system/dialog.h"
#include "editor/editor_camera.h"
#include "env.h"
#include "geometry/surface_mesh/shapes.h"
#include "imgui.h"
#include "logger/logger.h"
#include "physics_engine/collision_detector.h"
#include "physics_engine/physics_components.h"
#include "physics_engine/simulation.h"
#include "procedual_generator/landscape.h"
#include "quadruped/little_dog.h"
#include "robotics/robot.h"
#include "scene/frame_inputs.h"
#include "scene/imported_scene.h"
#include "scene/mesh_build.h"
#include "scene/model.h"
#include "scene/model_asset_providers.h"
#include "scene/render_proxies.h"
#include "scene/render_records.h"
#include "scene/transform_hierarchy.h"
#include "utils/format.hpp"
#include "world/name.h"
#include "world/owned_by.h"
#include <algorithm>
#include <cstdlib>
#include <memory>
#include <vector>

namespace vernon {
namespace {

// The viewport's size until its window reports one.
constexpr std::array<u32, 2> initial_viewport_extent{1280, 720};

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

} // namespace

void ViewportSystem::update() {
    auto rendered = viewport_->render(camera_);
    if (!rendered) {
        VERNON_PANIC("Failed to render the editor viewport: {}", rendered.unwrap_err());
    }
}

SimulationSystem::SimulationSystem(world::World &world) : world_(&world) {}

SimulationSystem::~SimulationSystem() = default;

void SimulationSystem::addRobot(std::unique_ptr<robotics::Robot> robot) { robots_.push_back(std::move(robot)); }

void SimulationSystem::simulatorBegin() { start_ = true; }

void SimulationSystem::simulatorStop() { start_ = false; }

void SimulationSystem::fixedUpdate() {
    if (!start_) {
        return;
    }
    auto contacts = physics::detectContacts(*world_);
    if (!contacts) {
        VERNON_PANIC("Failed to detect contacts: {}", contacts.unwrap_err());
    }
    for (auto &robot : robots_) {
        robot->update(contacts.unwrap());
    }
    auto stepped = physics::simulate(*world_, contacts.unwrap(), tickInterval().count());
    if (!stepped) {
        VERNON_PANIC("Failed to simulate: {}", stepped.unwrap_err());
    }
}

void SimulationSystem::update() {}

RobotSim::RobotSim(bool vsync)
    : Application("Vernon", 1280, 720,
                  GUIConfig{Resizable, vernon_base_dir + "applications/robot_simulator/imgui.ini", -1, vsync}),
      fsm_(BaseState) {
    world_.addView<TransformHierarchy>();
    world_.addView<RenderProxies>();
    // imgui ini config setup
    GUI &gui = *getGUI();
    // fsm setup
    // clang-format off
    fsm_.transition<MouseEvent>(BaseState, [this](const MouseEvent &event) {
        // handle mouse event in base state
        return mouseEventHandler(event);
    }).transition<WheelEvent>(BaseState, [this](const WheelEvent &event) {
        cameraDolly(event.offset);
        return BaseState;
    }).transition<KeyboardEvent>(BaseState, [this](const KeyboardEvent &event) {
        // handle keyboard event in base state
        return keyboardEventHandler(event);
    }).transition<KeyboardEvent>(InSimState, [this](const KeyboardEvent &event) {
        if (event.action == KeyPress) {
            switch (event.key) {
            case Key_U:
                simulatorEnd();
                return BaseState;
            default:
                // VLogging.getLogger("Editor").VWarning("key {} not support", event.key());
                break;
            }
        }
        return InSimState;
    });
    // clang-format on

    // create dock space
    gui.buildDockSpace();
    // visualized window
    visual_window_ = gui.buildElement<Window>("Visualizer");
    visual_window_->hideTabBar() = true;

    // hierarchy window
    Window *hierarchy_window_ = gui.buildElement<Window>("Scene Hierarchy");
    hierarchy_window_->flags() = ImGuiWindowFlags_NoScrollbar;
    // scene hierarchy
    heirarchy_root_ = gui.buildElement<TreeNode>("Transform Tree");
    hierarchy_window_->addChild(heirarchy_root_);

    // assets window
    Window *asset_window = gui.buildElement<Window>("Assets");

    FileDialog *file_browser = gui.buildElement<FileDialog>("Browser");
    asset_window->addChild(file_browser);

    file_browser->setSuffix(".obj;.stl;.gltf;.glb;.urdf;.sdf");
    file_browser->select_file_handler = [this](const std::string &path) {
        if (path.find(".urdf") != std::string::npos) {
            loadRobotDescriptionFile(path);
        } else {
            loadModelFile(path);
        }
        updateHierarchy();
    };

    // auto *file_dialog_ex =
    //     gui.buildElement<FileDialogEx>("Browser", ".obj;.gltf;.urdf;.sdf", vernon_base_dir + "robotics/models");
    // file_dialog_ex->select_file_handler = [this](const std::string &path) { loadRobotDescriptionFile(path); };
    // asset_window->addChild(file_dialog_ex);

    // property window
    property_window_ = gui.buildElement<Window>("Property");

    // toolbar window
    Window *toolbar_window = gui.buildElement<Window>("ToolBar");

    toolbar_window->hideTabBar() = true;

    // setup menubar
    auto *menu_bar = gui.buildElement<MenuBar>();
    menu_bar->addChild(menu_bar);

    auto *file_menu = gui.buildElement<Menu>("File");
    file_menu->addChild(gui.buildElement<MenuItem>("Open", "Ctrl+0"));
    file_menu->addChild(gui.buildElement<MenuItem>("Save", "Ctrl+S"));
    file_menu->addChild(gui.buildElement<MenuItem>("Save as"));

    menu_bar->addChild(file_menu);

    menu_bar->addChild(gui.buildElement<Menu>("Edit"));
    menu_bar->addChild(gui.buildElement<Menu>("View"));

    auto *help_menu = gui.buildElement<Menu>("Help");
    menu_bar->addChild(help_menu);

    help_menu->addChild(gui.buildElement<MenuItem>("Version"));

    auto *box_btn = gui.buildElement<Button>("Cube");
    box_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshCube);
        }
    });
    auto *sphere_btn = gui.buildElement<Button>("Sphere");
    sphere_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshSphere);
        }
    });
    auto *plane_btn = gui.buildElement<Button>("Plane");
    plane_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshPlane);
        }
    });
    auto *cylinder_btn = gui.buildElement<Button>("Cylinder");
    cylinder_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshCylinder);
        }
    });

    auto *capsule_btn = gui.buildElement<Button>("Capsule");
    capsule_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshCapsule);
        }
    });

    auto *cone_btn = gui.buildElement<Button>("Cone");
    cone_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshCone);
        }
    });
    auto *arrow_btn = gui.buildElement<Button>("Arrow");
    arrow_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshArrow);
        }
    });
    auto *double_arrow_btn = gui.buildElement<Button>("DoubleArrow");
    double_arrow_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshDoubleArrow);
        }
    });
    auto *torus_btn = gui.buildElement<Button>("Torus");
    torus_btn->subscribe<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshTorus);
        }
    });
    toolbar_window->addChild(box_btn);
    toolbar_window->addChild(sphere_btn);
    toolbar_window->addChild(plane_btn);
    toolbar_window->addChild(cylinder_btn);
    toolbar_window->addChild(capsule_btn);
    toolbar_window->addChild(cone_btn);
    toolbar_window->addChild(arrow_btn);
    toolbar_window->addChild(double_arrow_btn);
    toolbar_window->addChild(torus_btn);
    for (const auto &[label, operation] :
         {std::pair{"Move", GizmoOperation::Translate}, std::pair{"Rotate", GizmoOperation::Rotate},
          std::pair{"Scale", GizmoOperation::Scale}}) {
        auto *gizmo_btn = gui.buildElement<Button>(label);
        gizmo_btn->subscribe<MouseEvent>([this, operation = operation](const MouseEvent &event) {
            if (event.buttons == LeftButton) {
                gizmo_.setOperation(operation);
            }
        });
        toolbar_window->addChild(gizmo_btn);
    }

    toolbar_window->addChild(menu_bar);

    toolbar_window->flags() = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_MenuBar;

    // setup scene
    sceneSetup();

    // update hierachy window
    updateHierarchy();
}

void RobotSim::sceneSetup() {
    // The sun shines down and away from the camera.
    const world::Entity sun =
        spawnPart(world_, "sun", {},
                  Camera::lookAt(Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 1, -1), Eigen::Vector3d::UnitZ())
                      .expect("the sun's direction is not along up"));
    world_.set(sun, Sunlight{Eigen::Vector3f::Constant(0.5F)}).expect("the sun is alive");
    camera_ = EditorCamera::spawn(world_, "camera", Eigen::Vector3d(0, -6, 2), Eigen::Vector3d(0, 0, 1),
                                  Eigen::Vector3d::UnitZ())
                  .expect("the camera looks across up")
                  .entity();

    auto viewport = EditorViewport::create(world_, initial_viewport_extent, "cubemaps/skybox");
    if (!viewport) {
        VERNON_PANIC("Failed to create the editor viewport: {}", viewport.unwrap_err());
    }
    viewport_system_ = addSystem<ViewportSystem>(std::move(viewport).unwrap(), camera_);
    simulation_system_ = addSystem<SimulationSystem>(world_);
    addDependency(simulation_system_, viewport_system_);
    // loadModelFile(vernon_base_dir + "assets/models/trees/trees9.obj");
    // loadModelFile(vernon_base_dir + "assets/models/mary/Marry.obj");
    // loadModelFile(vernon_base_dir + "assets/models/floor/floor.obj");
    // loadModelFile(vernon_base_dir + "assets/resources/objects/backpack/backpack.obj");
    // loadModelFile(vernon_base_dir + "assets/models/sphere/sphere.obj");
    // loadModelFile(vernon_base_dir + "assets/models/bunny.obj");
    // loadModelFile(vernon_base_dir + "assets/models/David328.obj");
    // loadModelFile(vernon_base_dir + "assets/models/Cat_head.obj");
    // loadModelFile(vernon_base_dir + "assets/models/Nefertiti_face.obj");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_hip_pitch_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_hip_roll_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_thigh_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_calf_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_ankle_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/base_link.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_hip_pitch_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_hip_roll_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_thigh_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_calf_1.stl");
    // loadModelFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_ankle_1.stl");

    // setup window handler
    visual_window_->addMouseEventHandler([this](const MouseEvent &event) { fsm_.step<MouseEvent>(event); });
    visual_window_->addKeyboardEventHandler([this](const KeyboardEvent &event) { fsm_.step<KeyboardEvent>(event); });
    visual_window_->addWheelEventHandler([this](const WheelEvent &event) { fsm_.step<WheelEvent>(event); });

    visual_window_->subscribe<ResizeEvent>([this](const ResizeEvent &event) {
        const Eigen::Vector2f resolution = event.new_size.cwiseProduct(getGUI()->dpi()).cwiseMax(1.0F);
        auto resized =
            viewport_system_->viewport().resize({static_cast<u32>(resolution.x()), static_cast<u32>(resolution.y())});
        if (!resized) {
            VERNON_PANIC("Failed to resize the editor viewport: {}", resized.unwrap_err());
        }
    });
    VisualEffect &win_visual = visual_window_->visual();

    win_visual.addVisualCallback([this](const Painter &painter) {
        EditorViewport &viewport = viewport_system_->viewport();
        painter.fillRectImage(Rectangle(), viewport.display());
        if (fsm_.currentState() == BaseState) {
            const auto [width, height] = viewport.extent();
            const render::FrameView view = Camera::cast(world_, camera_)
                                               .expect("the editor camera is placed")
                                               .frameView(static_cast<f64>(width) / height);
            const Eigen::Vector2f &origin = visual_window_->globalPosition();
            gizmo_.manipulate(world_, view, viewport.selection(),
                              Eigen::AlignedBox2f(origin, origin + visual_window_->size()));
        }
        inspector_.refresh();
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", getGUI()->fps()));
    });
}

void RobotSim::loadRobotDescriptionFile(const std::string &path) {
    // simulation_system->loadRobotDescriptionFile(path);
    // updateHierarchy();
    loadProject();
}

void RobotSim::loadModelFile(const std::string &path) {
    auto prefab = importModel(path);
    if (!prefab) {
        VLogging.getLogger("Editor").VError("cannot load {}: {}", path, prefab.unwrap_err());
        return;
    }
    if (auto spawned = spawn(world_, *prefab.unwrap()); !spawned) {
        VLogging.getLogger("Editor").VError("cannot load {}: {}", path, spawned.unwrap_err());
    }
}

void RobotSim::loadProject() {
    simulation_system_->addRobot(std::make_unique<LittleDog>(world_));
    spawnGround(world_, -0.146);
}

void RobotSim::createBasicGeometry(BasicObjectType type) {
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
    const world::Entity entity = spawnPart(world_, "geometry", {}, utils::RigidTransform<f64, 3>{});
    const Mesh mesh = Mesh::spawn(world_, "geometry", entity, buildGeometry(std::move(shape)).expect("shapes build"))
                          .expect("a new part is alive");
    world_.set(entity, MeshRenderer{mesh.entity(), {}}).expect("a new part is alive");
    updateHierarchy();
}

void RobotSim::inspect(world::Entity entity) { inspector_.show(world_, entity, *getGUI(), property_window_); }

void RobotSim::buildHierarchy(world::Entity entity, TreeNode *parent_node) {
    const auto name = world_.get<world::Name>(entity);
    auto *node = getGUI()->buildElement<TreeNode>(name ? name->get().value : world::describe(entity));
    parent_node->addChild(node);
    node->subscribe<MouseEvent>([entity, this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            inspect(entity);
        }
    });
    for (const world::Entity part : world_.sources<world::OwnedBy>(entity)) {
        if (world_.has<ParentFromLocal>(part)) {
            buildHierarchy(part, node);
        }
    }
}

void RobotSim::updateHierarchy() {
    heirarchy_root_->closeChildren();
    // Records are not placed, so the hierarchy shows the placed entities only.
    std::vector<world::Entity> roots;
    world_.each<world::Name, ParentFromLocal>([&](world::Entity entity, const world::Name &, const ParentFromLocal &) {
        if (!world_.has<world::OwnedBy>(entity)) {
            roots.push_back(entity);
        }
    });
    for (const world::Entity root : roots) {
        buildHierarchy(root, heirarchy_root_);
    }
}

RobotSimState RobotSim::mouseEventHandler(const MouseEvent &event) {
    if (event.buttons == LeftButton && TransformGizmo::holdsMouse()) {
        return BaseState;
    }
    if (event.buttons == LeftButton) {
        if (event.modifiers == ControlModifier) {
            if (event.action == MousePress) {
                cur_cursor_pos = event.position;
                return BaseState;
            } else if (event.action == MouseMove) {
                cameraTurn(event.position);
                return BaseState;
            } else if (event.action == MouseRelease) {
                cur_cursor_pos = event.position;
                return BaseState;
            }
        } else if (event.modifiers == ShiftModifier) {
            if (event.action == MousePress) {
                cur_cursor_pos = event.position;
                addToSelection(event.position);
                return BaseState;
            } else if (event.action == MouseMove) {
                cur_cursor_pos = event.position;
                return BaseState;
            } else if (event.action == MouseRelease) {
                cur_cursor_pos = event.position;
                return BaseState;
            }
        } else {
            // select object
            if (event.action == MousePress) {
                cur_cursor_pos = event.position;
                selectEntity(event.position);
                return BaseState;
            } else if (event.action == MouseMove) {
                // nothing
                cur_cursor_pos = event.position;
                return BaseState;
            } else if (event.action == MouseRelease) {
                cur_cursor_pos = event.position;
                return BaseState;
            }
        }
    } else if (event.buttons == RightButton) {
        if (event.modifiers == ControlModifier) {
            // nothing
        } else if (event.modifiers == NoModifier) {
            if (event.action == MousePress) {
                cur_cursor_pos = event.position;
                return BaseState;
            } else if (event.action == MouseMove) {
                cameraOrbit(event.position);
                return BaseState;
            } else if (event.action == MouseRelease) {
                cur_cursor_pos = event.position;
                return BaseState;
            }
        }
    } else {
        // No Button
        if (event.modifiers == NoModifier) {
            return BaseState;
        }
    }
    return BaseState;
}

RobotSimState RobotSim::keyboardEventHandler(const KeyboardEvent &event) {
    if (event.action == KeyPress) {
        switch (event.key) {
        // The camera looks along its -z, with +y toward the image's top row.
        case Key_W:
            cameraFly(-Eigen::Vector3d::UnitZ());
            break;
        case Key_A:
            cameraFly(-Eigen::Vector3d::UnitX());
            break;
        case Key_S:
            cameraFly(Eigen::Vector3d::UnitZ());
            break;
        case Key_D:
            cameraFly(Eigen::Vector3d::UnitX());
            break;
        case Key_Q:
            cameraFly(Eigen::Vector3d::UnitY());
            break;
        case Key_E:
            cameraFly(-Eigen::Vector3d::UnitY());
            break;
        case Key_Y:
            simulatorBegin();
            return InSimState;
        case Key_Space:
            openOptionMenu();
            break;
        default:
            // VLogging.getLogger("Editor").VWarning("key {} not support",
            // event.key());
            break;
        }
    } else if (event.action == KeyRelease) {
        switch (event.key) {
        case Key_Space:
            closeOptionMenu();
            break;
        default:
            break;
        }
    }
    return BaseState;
}

Option<world::Entity> RobotSim::entityAt(const Eigen::Vector2f &screen_pos) {
    const Eigen::Vector2f pixel = screen_pos.cwiseProduct(getGUI()->dpi());
    if (pixel.x() < 0.0F || pixel.y() < 0.0F) {
        return none;
    }
    auto picked = viewport_system_->viewport().pick({static_cast<u32>(pixel.x()), static_cast<u32>(pixel.y())});
    if (!picked) {
        VERNON_PANIC("Failed to pick in the editor viewport: {}", picked.unwrap_err());
    }
    return picked.unwrap();
}

void RobotSim::selectEntity(const Eigen::Vector2f &screen_pos) {
    const Option<world::Entity> hit = entityAt(screen_pos);
    viewport_system_->viewport().setSelection(hit ? std::vector<world::Entity>{*hit} : std::vector<world::Entity>{});
    if (hit) {
        inspect(*hit);
    }
}

void RobotSim::addToSelection(const Eigen::Vector2f &screen_pos) {
    const Option<world::Entity> hit = entityAt(screen_pos);
    if (hit) {
        viewport_system_->viewport().addToSelection(*hit);
        inspect(*hit);
    }
}

void RobotSim::cameraFly(const Eigen::Vector3d &axis) {
    const EditorCamera flown = camera();
    flown.fly(axis * (flown.rig().focus_distance / static_cast<f64>(std::max<long long>(getGUI()->fps(), 1))));
}

void RobotSim::cameraTurn(const Eigen::Vector2f &screen_pos) {
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    camera().turn(prev_cursor_pos.cast<f64>(), cur_cursor_pos.cast<f64>(), visualExtent());
}

void RobotSim::cameraDolly(const Eigen::Vector2f &delta) {
    // A wheel notch moves a tenth of the way to the focus.
    const EditorCamera dollied = camera();
    dollied.dolly(0.1 * delta.y() * dollied.rig().focus_distance);
}

void RobotSim::cameraOrbit(const Eigen::Vector2f &screen_pos) {
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    camera().orbit(prev_cursor_pos.cast<f64>(), cur_cursor_pos.cast<f64>(), visualExtent());
}

EditorCamera RobotSim::camera() { return EditorCamera::cast(world_, camera_).expect("the editor camera stays one"); }

std::array<f64, 2> RobotSim::visualExtent() const {
    return {static_cast<f64>(visual_window_->width()), static_cast<f64>(visual_window_->height())};
}

void RobotSim::openOptionMenu() {
    /// TODO: open popup menu
    // if (menu) {
    //     menu->close();
    // }
    // menu = visual_window->addChildElement<PopupMenu>();
    // menu->addItem("Vertex Mode")
    //     ->subscribe<TriggerEvent>(
    //         [this](const TriggerEvent &event) { utils::println("vertex mode"); });
    // menu->addItem("Edge Mode")->subscribe<TriggerEvent>([this](const TriggerEvent &event) {
    //     utils::println("edge mode");
    // });
    // menu->addItem("Face Mode")->subscribe<TriggerEvent>([this](const TriggerEvent &event) {
    //     utils::println("face mode");
    // });
    // menu->addItem("Normal")->subscribe<TriggerEvent>(
    //     [this](const TriggerEvent &event) { utils::println("normal mode"); });
}

void RobotSim::closeOptionMenu() {
    /// TODO: close popup menu
}

void RobotSim::simulatorBegin() { simulation_system_->simulatorBegin(); }

void RobotSim::simulatorEnd() { simulation_system_->simulatorStop(); }

// The systems draw and simulate the world, so they must go before it does.
RobotSim::~RobotSim() { removeAllSystems(); }

} // namespace vernon
