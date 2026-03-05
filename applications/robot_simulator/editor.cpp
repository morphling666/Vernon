#include "editor.h"
#include "arch/ui_system/dialog.h"
#include "arch/ui_system/menu_bar.h"
#include "arch/ui_system/tree_view.h"
#include "camera_control.h"
#include "editor/module_lib.h"
#include "editor/node/robot.h"
#include "env.h"
#include "geometry/surface_mesh/arrow_mesh.h"
#include "geometry/surface_mesh/box_mesh.h"
#include "geometry/surface_mesh/capsule_mesh.h"
#include "geometry/surface_mesh/cone_mesh.h"
#include "geometry/surface_mesh/cylinder_mesh.h"
#include "geometry/surface_mesh/plane_mesh.h"
#include "geometry/surface_mesh/sphere_mesh.h"
#include "geometry/surface_mesh/torus_mesh.h"
#include "imgui.h"
#include "logger/logger.h"
#include "physics_engine/particle.h"
#include "physics_engine/rigid_body.h"
#include "physics_engine/simulator.h"
#include "procedual_generator/landscape.h"
#include "quadruped/little_dog.h"
#include "render/pass/bloom.h"
#include "render/pass/bound_renderer.h"
#include "render/pass/coord_shading.h"
#include "render/pass/deferred_shading.h"
#include "render/pass/outline_pass.h"
#include "render/pass/ssao.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"
#include "scene/gltf.h"
#include "scene/importer.h"
#include "utils/format.hpp"
#include <cstdlib>
#include <memory>
#include <vector>

namespace vernon {

EditorRenderSystem::EditorRenderSystem(Scene *scene, DirectionalLight *sun_light) : render::RenderSystem(scene) {
    // setup render pass
    // std::array<std::string, 6> faces{
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/posx.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/negx.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/posy.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/negy.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/posz.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/negz.jpg",
    // };
    std::array<std::string, 6> faces{
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/right.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/left.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/top.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/bottom.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/front.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/back.jpg",
    };
    // cubemap
    auto *cubemap_pass = buildRenderPass<render::CubeMapEnvironmentPass>(scene->renderContext(), faces);
    // std::shared_ptr<render::BloomPass> bloom_pass = render_graph.buildPass<render::BloomPass>(2048, 2048, 2);
    // forward pass, shadow pass + cubmap pass shading pass
    // shading_pass = scene->buildRenderPass<render::ForwardShading>(scene->renderContext(), scene->meshPass());
    // shadow_pass = scene->buildRenderPass<render::CascadedShadowMapPass>(scene->renderContext(), scene->meshPass(),
    //                                                                     sun_light, 2048, 2048);
    shadow_pass_ =
        buildRenderPass<render::ShadowMapPass>(scene->renderContext(), sun_light, scene->getMeshRenderer(), 2048, 2048);
    shading_pass_ = buildRenderPass<render::ForwardPass>(scene->renderContext(), scene->getMeshRenderer(),
                                                         shadow_pass_->lightVPPort(), shadow_pass_->shadowMapPort());
    // shading_pass_ = buildRenderPass<render::ForwardPass>(scene->renderContext(), scene->getMeshPass());
    // auto *bvh_pass = buildRenderPass<render::BVHRenderPass>(scene->renderContext(), &scene->bvh());
    // auto *coord_pass = buildRenderPass<render::CoordinatorRenderPass>(scene->renderContext(),
    // scene->getCoordinator()); auto *outline_pass = buildRenderPass<render::OutlinePass>(scene->renderContext(),
    // scene->getMeshPass());
    //  shading_pass = scene->buildRenderPass<render::ForwardPass>(scene->renderContext(), scene->getMeshPass());
    //  std::shared_ptr<render::GeometryPass> gbuffer_pass =
    //      render_graph.buildPass<render::GeometryPass>(scene->renderContext(), shadow_pass, shading_pass);
    //  std::shared_ptr<render::LightingPass> light_pass =
    //      render_graph.buildPass<render::LightingPass>(scene->renderContext(), gbuffer_pass, scene->framebuffer());
    //  std::shared_ptr<render::SSAOPass> ao_pass = render_graph.buildPass<render::SSAOPass>(gbuffer_pass);
    cubemap_pass->prolog = [this, scene]() {
        // after shadow pass, bind default framebuffer for cubemap pass and shading pass
        const render::FrameBuffer &framebuffer = scene->framebuffer();
        VernonOpenGLBackend.glViewport(0, 0, framebuffer.width(), framebuffer.height());
        framebuffer.bind();
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };

    addDependency(shadow_pass_, cubemap_pass);
    // addDependency(cubemap_pass, shading_pass);
    addDependency(cubemap_pass, shading_pass_);
    // addDependency(shading_pass_, bvh_pass);
    // addDependency(shading_pass_, outline_pass);
    // addDependency(shading_pass_, coord_pass);
}

SimulationSystem::SimulationSystem(Scene *scene) : scene_(scene) {}

void SimulationSystem::loadRobotDescriptionFile(const std::string &path) {
    robotics::URDFLoader loader(path);
    std::shared_ptr<robotics::Robot> robot = std::make_shared<robotics::Robot>();
    loader >> *robot;
    robots_[robot->name()] = robot.get();

    scene_->addObject(robot);

    Eigen::VectorXd gv(robot->degreeOfFreedom());
    gv.setZero();
    Eigen::VectorXd configuration(robot->configLength());
    configuration.setZero();
    // configuration(0) = PI / 3;
    // state of little dog
    configuration(0) = 1;
    configuration(1) = 0;
    configuration(2) = 0;
    configuration(3) = 0;
    // configuration(0) = std::cos(PI / 6);
    // configuration(1) = 0.5;
    // configuration(2) = 0;
    // configuration(3) = 0;
    robot->setStateVector(configuration, gv);
    // rigidbody test
    // std::shared_ptr<Object> pen = std::make_shared<Object>("pen");
    // auto *pen_geo_comp = pen->addGeometryComponent<DeformableMeshComponent>();
    // auto capsule_geo = std::make_shared<geometry::DeformableMesh>();
    // CapsuleMeshCreator creator(0.2, 0.1);
    // creator.build(capsule_geo.get());
    // pen_geo_comp->setMesh(capsule_geo);
    // pen_geo_comp->setMaterial(utils::makeCopyOnWrite<render::BlinnPhongMaterial>());
    // auto *pen_cld_comp = pen->addColliderComponent<CapsuleColliderComponent<float, 3>>();
    // auto capsule_cld = std::make_shared<geometry::CapsuleCollider3f>(0.2, 0.1);
    // pen_cld_comp->setCollider(capsule_cld);
    // auto *rigid = pen->setPhysicsMaterial<physics::RigidBody>(pen.get());
    // rigid->setMass(10);
    // Eigen::Matrix3d inertia(Eigen::Matrix3d::Identity());
    // inertia.diagonal() = Eigen::Vector3d(0.271442, 0.271442, 0.0615385);
    // rigid->setInertia(inertia);
    // // rigid->inferInertiaFromGeometry();
    // Eigen::Vector<double, 7> q(Eigen::Vector<double, 7>::Zero());
    // q(0) = std::cos(M_PI / 6);
    // q(1) = 0;
    // q(2) = 0.5;
    // q(3) = 0;
    // rigid->updateConfiguration(physics::MotionVectord::Zero(), q);
    // scene_->addObject(pen);

    // add plane as ground
    std::shared_ptr<Object> ground = std::make_shared<Object>("ground");
    auto plane = std::make_shared<DeformableMesh>();
    PlaneMeshCreator plane_creator(10, 10);
    plane_creator.build(plane.get());

    auto *plane_comp = ground->addGeometryComponent<DeformableMeshComponent>();
    plane_comp->setMesh(plane);
    plane_comp->rotate(M_PI / 2, Eigen::Vector3f(1, 0, 0), utils::Transform3f::ImplUpdate);
    plane_comp->translate(Eigen::Vector3f(0, 0, -0.2), utils::Transform3f::FrameUpdate);
    auto cld = std::make_shared<BoxCollider3f>(Eigen::Vector3f(10, 10, 4), Eigen::Vector3f(0, 0, -2.2));
    auto *cld_comp = ground->addColliderComponent<BoxColliderComponent<float, 3>>();
    cld_comp->setCollider(cld);
    // auto *rigid_body = ground->setPhysicsMaterial<physics::RigidBody>(ground.get());
    auto *particle = ground->setPhysicsMaterial<physics::Particle>(ground.get());
    auto tile = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
    tile.sharedWrite()->setDiffuseMap(vernon_base_dir + "assets/models/cube/checker.png");
    plane_comp->setMaterial(tile);
    // collidable but no update
    ground->freeze() = true;
    scene_->addObject(ground);
}

void SimulationSystem::addRobot(robotics::Robot *robot) { robots_[robot->name()] = robot; }

void SimulationSystem::simulatorBegin() {
    if (!sim_) {
        sim_ = std::make_unique<physics::PhysicsSimulator>(tickInterval());
        sim_->bindScene(scene_);
        start_ = true;
    }
}

void SimulationSystem::simulatorStop() { start_ = false; }

void SimulationSystem::fixedUpdate() {
    for (auto &[name, robot] : robots_) {
        Eigen::VectorXd config = Eigen::VectorXd::Zero(robot->configLength());
        config(0) = 1;
        auto *multibody = static_cast<physics::MultiBody *>(robot->physicsMaterial());

        auto rand = [](float amp) { return amp * (2.0f * float(std::rand()) / RAND_MAX - 1.0f); };

        // amplitudes (keep small to avoid exploding visuals)
        const float hip_amp = M_PI / 18;  // ~10°
        const float knee_amp = M_PI / 12; // ~15°

        // neutral pose
        const float hip_base = -M_PI / 6;
        const float knee_base = M_PI / 3;

        auto set_joint = [&](const char *name, float value) {
            auto off = multibody->stateOffset(name);
            config(off.first) = value;
        };

        // front left
        set_joint("front_left_hip_pitch", hip_base + rand(hip_amp));
        set_joint("front_left_knee", knee_base + rand(knee_amp));

        // front right
        set_joint("front_right_hip_pitch", hip_base + rand(hip_amp));
        set_joint("front_right_knee", knee_base + rand(knee_amp));

        // back left
        set_joint("back_left_hip_pitch", -hip_base + rand(hip_amp));
        set_joint("back_left_knee", -knee_base + rand(knee_amp));

        // back right
        set_joint("back_right_hip_pitch", -hip_base + rand(hip_amp));
        set_joint("back_right_knee", -knee_base + rand(knee_amp));

        robot->setStateVector(config, Eigen::VectorXd::Zero(robot->degreeOfFreedom()));
    }
    if (sim_ && start_) {
        auto collisions = sim_->collisionDetection();
        // add robot controller here
        for (auto &robot : robots_) {
            robot.second->update(collisions);
        }
        sim_->update(collisions);
    }
}

void SimulationSystem::update() {}

RobotSim::RobotSim()
    : Application("Vernon", 1280, 720,
                  GUIConfig{Resizable, vernon_base_dir + "../applications/robot_simulator/imgui.ini"}),
      fsm_(BaseState), scene_("Scene") {
    // imgui ini config setup
    GUI &gui = *getGUI();
    // bind little dog
    ModuleLib::instance().bindAdaptor<LittleDog, ObjectAdaptor>("Object");
    // fsm setup
    // clang-format off
    fsm_.transition<MouseEvent>(BaseState, [this](const MouseEvent &event) {
        // handle mouse event in base state
        return mouseEventHandler(event);
    }).transition<WheelEvent>(BaseState, [this](const WheelEvent &event) {
        cameraViewScale(event.offset);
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

    file_browser->setSuffix(".obj;.stl;.gltf;.urdf;.sdf");
    file_browser->select_file_handler = [this](const std::string &path) {
        if (path.find(".gltf") != std::string::npos) {
            loadSceneDescriptionFile(path);
        } else if (path.find(".urdf") != std::string::npos) {
            loadRobotDescriptionFile(path);
        } else {
            loadObjectFile(path);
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
    box_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshCube);
        }
    });
    auto *sphere_btn = gui.buildElement<Button>("Sphere");
    sphere_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshSphere);
        }
    });
    auto *plane_btn = gui.buildElement<Button>("Plane");
    plane_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshPlane);
        }
    });
    auto *cylinder_btn = gui.buildElement<Button>("Cylinder");
    cylinder_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshCylinder);
        }
    });

    auto *capsule_btn = gui.buildElement<Button>("Capsule");
    capsule_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshCapsule);
        }
    });

    auto *cone_btn = gui.buildElement<Button>("Cone");
    cone_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshCone);
        }
    });
    auto *arrow_btn = gui.buildElement<Button>("Arrow");
    arrow_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshArrow);
        }
    });
    auto *double_arrow_btn = gui.buildElement<Button>("DoubleArrow");
    double_arrow_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            createBasicGeometry(BasicObjectType::MeshDoubleArrow);
        }
    });
    auto *torus_btn = gui.buildElement<Button>("Torus");
    torus_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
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

    toolbar_window->addChild(menu_bar);

    toolbar_window->flags() = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_MenuBar;

    // setup scene
    sceneSetup();

    // update hierachy window
    updateHierarchy();
}

void RobotSim::sceneSetup() {
    scene_.initScene();

    std::shared_ptr<DirectionalLight> sun_light =
        std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene_.addLight(sun_light);
    // scene_.addLight(std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(0.5, 0.5, 0.5)));
    // scene_.addLight(std::make_shared<PointLight>(Eigen::Vector3f(10, 10, 10), Eigen::Vector3f(2, 2, 2)));
    // scene_.addLight(std::make_shared<PointLight>(Eigen::Vector3f(-10, 10, 10), Eigen::Vector3f(2, 2, 2)));
    // scene_.addLight(std::make_shared<SpotLight>(Eigen::Vector3f(0, 30, 30), Eigen::Vector3f(0, -1, -1),
    //                                             Eigen::Vector3f(100, 100, 100), PI / 6, PI / 3));
    // scene_.addLight(std::make_shared<PointLight>(Eigen::Vector3f(0, 30, 30), Eigen::Vector3f(100, 100, 100)));

    float z_near = 0.1f;
    float z_far = 1000.0f;
    // default camera
    // auto default_camera = std::make_shared<PerspectiveCamera>(Eigen::Vector3f(0.0f, 2.0f, 6.0f),
    //                                                           Eigen::Vector3f(0, 1.0f, 0), Eigen::Vector3f(0, 1, 0));
    PerspCameraParam param;
    // param.eye = Eigen::Vector3f(0.0f, -2.0f, 0.0f);
    // param.focus = Eigen::Vector3f(0, 0, 0);
    param.eye = Eigen::Vector3f(0.0f, 2.0, 6.0);
    param.focus = Eigen::Vector3f(0, 1.0, 0);
    param.width = scene_.width();
    param.height = scene_.height();
    param.z_near = z_near;
    param.z_far = z_far;
    // auto default_camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 0, 1));
    auto default_camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 1, 0));
    CameraId id = scene_.addCamera(default_camera);
    scene_.activeCameraById(id);

    // build system graph
    render_system_ = addSystem<EditorRenderSystem>(&scene_, sun_light.get());
    simulation_system_ = addSystem<SimulationSystem>(&scene_);
    // make scene system update after simulation system
    addDependency(simulation_system_, render_system_);
    // obj->addGeometry<geometry::BoxMesh>();
    // obj->addGeometry<geometry::SphereSurfaceMesh>();
    // obj->addGeometry<geometry::CapsuleMesh>(0.2, 1.0);
    // obj->addGeometry<geometry::PlaneMesh>(1.0, 1.0, 4, 4);
    // scene->addObject(obj);
    // loadObjectFile(vernon_base_dir + "assets/models/trees/trees9.obj");
    // loadObjectFile(vernon_base_dir + "assets/models/mary/Marry.obj");
    // loadObjectFile(vernon_base_dir + "assets/models/floor/floor.obj");
    // loadObjectFile(vernon_base_dir + "assets/resources/objects/backpack/backpack.obj");
    // loadObjectFile(vernon_base_dir + "assets/models/sphere/sphere.obj");
    // loadObjectFile(vernon_base_dir + "assets/models/bunny.obj");
    // loadObjectFile(vernon_base_dir + "assets/models/David328.obj");
    // loadObjectFile(vernon_base_dir + "assets/models/Cat_head.obj");
    // loadObjectFile(vernon_base_dir + "assets/models/Nefertiti_face.obj");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_hip_pitch_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_hip_roll_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_thigh_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_calf_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/left_ankle_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/base_link.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_hip_pitch_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_hip_roll_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_thigh_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_calf_1.stl");
    // loadObjectFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/meshes/right_ankle_1.stl");

    // setup window handler
    visual_window_->addMouseEventHandler([this](const MouseEvent &event) { fsm_.step<MouseEvent>(event); });
    visual_window_->addKeyboardEventHandler([this](const KeyboardEvent &event) { fsm_.step<KeyboardEvent>(event); });
    visual_window_->addWheelEventHandler([this](const WheelEvent &event) { fsm_.step<WheelEvent>(event); });

    visual_window_->addEventHandler<ResizeEvent>([this](const ResizeEvent &event) {
        float width = event.new_size.x();
        float height = event.new_size.y();
        auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene_.getActiveCamera());
        camera->setPerspective(M_PI / 4, width, height, camera->zNear(), camera->zFar());
        Eigen::Vector2f resolution = event.new_size.cwiseProduct(getGUI()->dpi());
        scene_.resize(resolution.x(), resolution.y());
        // gbuffer_pass->resize(resolution.x(), resolution.y());
        // ao_pass->resize(resolution.x(), resolution.y());
    });
    VisualEffect &win_visual = visual_window_->visual();

    // display framebuffer texture
    win_visual.addVisualCallback([this](const Painter &painter) {
        Rectangle rect;
        rect.uv_min = Eigen::Vector2f(0, 1);
        rect.uv_max = Eigen::Vector2f(1, 0);
        painter.fillRectImage(rect, scene_.framebuffer().texture(GL_COLOR_ATTACHMENT0));
        // painter.fillRectImage(rect, ao_pass->ssaoTexture());
        // painter.fillRectImage(rect, ao_pass->ssaoBlurTexture());
        // painter.fillRectImage(rect, gbuffer_pass->normalTexture());
        // painter.fillRectImage(rect, gbuffer_pass->positionTexture());
        // painter.fillRectImage(rect, gbuffer_pass->visibilityTexture());
        // painter.fillRectImage(rect, gbuffer_pass->depthTexture());
        // painter.fillRectImage(rect, gbuffer_pass->albedoTexture());
        // painter.fillRectImage(rect, bloom_pass->bloomTexture());
        // painter.fillRectImage(rect, scene_system->shadow_pass->getShadowTexture(0));
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", getGUI()->fps()));
    });
}

void RobotSim::loadRobotDescriptionFile(const std::string &path) {
    // simulation_system->loadRobotDescriptionFile(path);
    // updateHierarchy();
    // loadProject();
    // auto terrian = std::make_shared<MultilayerTerrian>(0.5f);
    // auto terrian = std::make_shared<Landscape>(0.5f);
    std::mt19937 rng{std::random_device{}()};
    std::uniform_real_distribution<f32> height_dist(-3.0, 6.0);
    std::uniform_real_distribution<f32> grid_dist(-50.0, 50.0);
    std::vector<Eigen::Vector3f> points;
    // for (int i = 0; i < 10000; ++i) {
    //     points.emplace_back(Eigen::Vector3f(grid_dist(rng), height_dist(rng), grid_dist(rng)));
    // }
    std::fstream point_cloud(vernon_base_dir + "../frontend/python/examples/robot/points_3d.txt");
    if (!point_cloud.is_open()) {
        VERNON_PANIC("open file failed");
        return;
    }
    std::string line;
    std::string cur_mtl_name;
    /// TODO: handle PBR extension
    while (getline(point_cloud, line)) {
        std::string value;
        std::stringstream ss(line);
        ss >> value;
        Eigen::Vector3f p(0, 0, 0);
        p(0) = std::stod(value);
        ss >> value;
        p(1) = -std::stod(value);
        ss >> value;
        p(2) = -std::stod(value);
        points.emplace_back(p);
    }
    // auto cells = buildFromPointCloud(points, 0.5);
    // auto cells = terrian->buildFromPointCloud(points);
    // terrian->buildTerrianCells(cells.begin(), cells.end(), [](const auto &cell) { return cell.second; });
    // scene_.addObject(terrian);
    // terrian->buildTerrianCells(IterTy begin, IterTy end, Func &&func)
    // SphereMeshCreator creator(0.2);
    // auto mesh = std::make_shared<NonDeformableMesh>("Sphere instance");
    // auto material = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
    // creator.build(mesh.get());
    // int grid_size = 20;
    // for (int i = 0; i < grid_size; ++i) {
    //     for (int j = 0; j < grid_size; ++j) {
    //         auto obj = std::make_shared<Object>(utils::format("Object {}{}", i, j));
    //         auto *comp = obj->addGeometryComponent<NonDeformableMeshComponent>(utils::format("Sphere {}{}", i, j));
    //         comp->setMesh(mesh);
    //         comp->translate(Eigen::Vector3f(-grid_size / 2 + i, grid_size / 2 + j, 0));
    //         comp->setMaterial(material);
    //         scene_.addObject(obj);
    //     }
    // }
}

void RobotSim::loadSceneDescriptionFile(const std::string &path) {
    // load gltf scene
    GLTF gltf;
    // std::string scene_path = vernon_base_dir + "assets/models/cave/cave.gltf";
    // std::string scene_path = vernon_base_dir + "assets/models/black_dragon_gltf/scene.gltf";
    // std::string scene_path = vernon_base_dir + "assets/models/skull_salazar_downloadable/scene.gltf";
    gltf.loadGLTF(path);
    gltf.addToScene(&scene_);
}

void RobotSim::loadObjectFile(const std::string &path) {
    // ObjectLoader loader(path);
    // std::shared_ptr<Object> object = std::make_shared<Object>();
    // loader >> *object;
    // scene->addObject(object);
    Importer importer(path);
    std::vector<std::shared_ptr<Object>> objects;
    importer >> objects;
    for (auto &obj : objects) {
        scene_.addObject(obj);
    }
}

void RobotSim::loadProject() {
    auto little_dog = std::make_shared<LittleDog>();
    scene_.addObject(little_dog);
    // add plane as ground
    std::shared_ptr<Object> ground = std::make_shared<Object>("ground");
    auto plane = std::make_shared<DeformableMesh>("plane");
    PlaneMeshCreator plane_creator(10, 10);
    plane_creator.build(plane.get());

    auto *plane_comp = ground->addGeometryComponent<DeformableMeshComponent>("plane_component");
    plane_comp->setMesh(plane);
    plane_comp->rotate(M_PI / 2, Eigen::Vector3f(1, 0, 0), utils::Transform3f::ImplUpdate);
    plane_comp->translate(Eigen::Vector3f(0, 0, -0.146), utils::Transform3f::FrameUpdate);
    auto cld = std::make_shared<BoxCollider3f>(Eigen::Vector3f(10, 10, 4), Eigen::Vector3f(0, 0, -2.146));
    auto *cld_comp = ground->addColliderComponent<BoxColliderComponent<float, 3>>("box_collider");
    cld_comp->setCollider(cld);
    // auto *rigid_body = ground->setPhysicsMaterial<physics::RigidBody>(ground.get());
    auto *particle = ground->setPhysicsMaterial<physics::Particle>(ground.get());
    auto tile = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
    tile.sharedWrite()->setDiffuseMap(vernon_base_dir + "assets/models/cube/checker.png");
    plane_comp->setMaterial(tile);
    // // collidable but no update
    ground->freeze() = true;

    scene_.addObject(ground);
    simulation_system_->addRobot(little_dog.get());
}

void RobotSim::createBasicGeometry(BasicObjectType type) {
    std::shared_ptr<Object> object = std::make_shared<Object>();
    switch (type) {
    case BasicObjectType::MeshPlane: {
        PlaneMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto plane = std::make_shared<DeformableMesh>();
        creator.build(plane.get());
        comp->setMesh(plane);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    case BasicObjectType::MeshSphere: {
        SphereMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto sphere = std::make_shared<DeformableMesh>();
        creator.build(sphere.get());
        comp->setMesh(sphere);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    case BasicObjectType::MeshCone: {
        ConeMeshCreator creator(0.2);
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto cone = std::make_shared<DeformableMesh>();
        creator.build(cone.get());
        comp->setMesh(cone);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    case BasicObjectType::MeshCube: {
        BoxMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto box = std::make_shared<DeformableMesh>();
        creator.build(box.get());
        comp->setMesh(box);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    case BasicObjectType::MeshCylinder: {
        CylinderMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto cylinder = std::make_shared<DeformableMesh>();
        creator.build(cylinder.get());
        comp->setMesh(cylinder);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    case BasicObjectType::MeshCapsule: {
        CapsuleMeshCreator creator(1.0, 0.2);
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto capsule = std::make_shared<DeformableMesh>();
        creator.build(capsule.get());
        comp->setMesh(capsule);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    case BasicObjectType::MeshArrow: {
        ArrowMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto arrow = std::make_shared<DeformableMesh>();
        creator.build(arrow.get());
        comp->setMesh(arrow);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    case BasicObjectType::MeshDoubleArrow: {
        DoubleArrowMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto double_arrow = std::make_shared<DeformableMesh>();
        creator.build(double_arrow.get());
        comp->setMesh(double_arrow);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    case BasicObjectType::MeshTorus: {
        TorusMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto torus = std::make_shared<DeformableMesh>();
        creator.build(torus.get());
        comp->setMesh(torus);
        auto basic = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
        comp->setMaterial(basic);
        break;
    }
    default:
        break;
    }
    if (object->geometries().size()) {
        scene_.addObject(object);
        updateHierarchy();
    }
}

void RobotSim::createTreeNode(Window *parent, Primitive3f *prim) {
    GUI &gui = *getGUI();
    parent->closeChildren();
    auto *property = gui.buildElement<TreeNode>(prim->name(), TreeNode::DefaultOpen | TreeNode::Framed);
    parent->addChild(property);
    inspector_.createUIElement(prim, gui, property);
}

void RobotSim::recursiveBuildHierarchy(const Primitive3f *obj, TreeNode *parent_node) {
    for (const auto &child : obj->children()) {
        if (const auto *prim = dynamic_cast<const Primitive3f *>(child)) {
            auto *node = getGUI()->buildElement<TreeNode>(prim->name());
            parent_node->addChild(node);
            auto *raw_prim = const_cast<Primitive3f *>(prim);
            // setup handler
            node->addEventHandler<MouseEvent>([raw_prim, this](const MouseEvent &event) {
                if (event.buttons == LeftButton) {
                    createTreeNode(property_window_, raw_prim);
                }
            });
            recursiveBuildHierarchy(prim, node);
        }
    }
}

void RobotSim::updateHierarchy() {
    // clear chidlren nodes
    heirarchy_root_->closeChildren();
    for (const auto &obj : scene_.getObjects()) {
        auto *node = getGUI()->buildElement<TreeNode>(obj->name());
        Object *raw_obj = obj.get();
        // setup handler
        node->addEventHandler<MouseEvent>([raw_obj, this](const MouseEvent &event) {
            if (event.buttons == LeftButton) {
                createTreeNode(property_window_, raw_obj);
            }
        });
        heirarchy_root_->addChild(node);
        recursiveBuildHierarchy(obj.get(), node);
    }
}

RobotSimState RobotSim::mouseEventHandler(const MouseEvent &event) {
    if (event.buttons == LeftButton) {
        if (event.modifiers == ControlModifier) {
            if (event.action == MousePress) {
                cur_cursor_pos = event.position;
                return BaseState;
            } else if (event.action == MouseMove) {
                cameraFocusMove(event.position);
                return BaseState;
            } else if (event.action == MouseRelease) {
                cur_cursor_pos = event.position;
                return BaseState;
            }
        } else if (event.modifiers == ShiftModifier) {
            if (event.action == MousePress) {
                cur_cursor_pos = event.position;
                addToSelectObject(event.position);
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
                selectObject(event.position);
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
                cameraRotateByFocus(event.position);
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
        case Key_W:
            cameraPositionMove(FORWARD);
            break;
        case Key_A:
            cameraPositionMove(LEFT);
            break;
        case Key_S:
            cameraPositionMove(BACKWARD);
            break;
        case Key_D:
            cameraPositionMove(RIGHT);
            break;
        case Key_Q:
            cameraPositionMove(UP);
            break;
        case Key_E:
            cameraPositionMove(DOWN);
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

void RobotSim::selectObject(const Eigen::Vector2f &screen_pos) {
    auto &camera = scene_.getActiveCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (visual_window_->width() >> 1)) / (visual_window_->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (visual_window_->height() >> 1)) / (visual_window_->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position()).normalized();

    geometry::Ray3f ray(camera->position(), dir);
    if (dynamic_cast<OrthographicCamera *>(camera.get())) {
        ray.position() = position - camera->zFar() * camera->direction();
        ray.setDirection(camera->direction());
    }
    std::cout << "ray position=" << ray.position() << std::endl;
    std::cout << "ray dir=" << ray.direction() << std::endl;
    ObjRayIntersection intersection;
    intersection.info = ObjRayIntersection::FaceInfo;
    scene_.rayIntersect(ray, intersection);
    // clear selected group
    selected_objects.clear();
    if (intersection.is_hit) {
        // add to selected group
        std::cout << "hit comp:" << intersection.comp->name() << std::endl;
        std::cout << "hit prim:" << intersection.obj->name() << std::endl;
        std::cout << "hit face:" << intersection.getFaceInfo().unwrap() << std::endl;
        selected_objects.insert(intersection.obj);
        // create panel
        createTreeNode(property_window_, intersection.obj);
    }
}

void RobotSim::addToSelectObject(const Eigen::Vector2f &screen_pos) {
    auto &camera = scene_.getActiveCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (visual_window_->width() >> 1)) / (visual_window_->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (visual_window_->height() >> 1)) / (visual_window_->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position()).normalized();

    geometry::Ray3f ray{camera->position(), dir};
    if (dynamic_cast<OrthographicCamera *>(camera.get())) {
        ray.position() = position - camera->zFar() * camera->direction();
        ray.setDirection(camera->direction());
    }

    ObjRayIntersection intersection;
    scene_.rayIntersect(ray, intersection);
    if (intersection.is_hit) {
        // append to selected group
        selected_objects.insert(intersection.obj);
        // only show the last hit node
        createTreeNode(property_window_, intersection.obj);
    }
}

void RobotSim::cameraPositionMove(Direction dir) {
    std::shared_ptr<Camera> camera = scene_.getActiveCamera();
    auto aabb = scene_.getBoundBox();
    float avg_len = aabb.size().norm() / 2;
    float move_rate = avg_len / getGUI()->fps();
    Eigen::Vector3f move_vec(0.0, 0.0, 0.0);
    switch (dir) {
    case FORWARD:
        move_vec = move_rate * camera->direction();
        break;
    case BACKWARD:
        move_vec = -move_rate * camera->direction();
        break;
    case LEFT:
        move_vec = move_rate * camera->u();
        break;
    case RIGHT:
        move_vec = -move_rate * camera->u();
        break;
    case UP:
        move_vec = move_rate * camera->v();
        break;
    case DOWN:
        move_vec = -move_rate * camera->v();
        break;
    }
    camera->translateInRefFrame(move_vec);
    // light_transport_coeff.clear();
    // for (auto &obj : objects) {
    //     vector<Vector3f> normals;
    //     vector<Vector3f> vertex;
    //     obj->get_mesh()->getNormal(normals);
    //     obj->get_mesh()->getVertex(vertex);
    //     light_transport_coeff[obj->get_mesh()] =
    //     prt.evalLightTransport(normals, vertex, camera.position);
    // }
}

void RobotSim::cameraFocusMove(const Eigen::Vector2f &screen_pos) {
    std::shared_ptr<Camera> actived_camera = scene_.getActiveCamera();
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    if (auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(actived_camera)) {
        Eigen::Vector2f offset = cur_cursor_pos - prev_cursor_pos;
        Eigen::Vector2f move(offset.x() / visual_window_->width(), -offset.y() / visual_window_->height());
        if (move.norm() < 1e-6)
            return;

        FPSCameraControl fps_control(visual_window_->width(), visual_window_->height());
        fps_control.moveCamera(camera.get(), prev_cursor_pos, screen_pos);
    }
}

void RobotSim::cameraViewScale(const Eigen::Vector2f &delta) {
    std::shared_ptr<Camera> actived_camera = scene_.getActiveCamera();
    if (auto camera = std::dynamic_pointer_cast<OrthographicCamera>(actived_camera)) {
        float scale_factor = 1.0;
        scale_factor = std::max(0.1, 1.0 + delta.y() / visual_window_->height());
        float left = camera->left() * scale_factor;
        float right = camera->right() * scale_factor;
        float bottom = camera->bottom() * scale_factor;
        float top = camera->top() * scale_factor;
        camera->setOrth(left, right, bottom, top, camera->zNear(), camera->zFar());
    } else if (auto camera =
                   std::dynamic_pointer_cast<PerspectiveCamera>(actived_camera)) { // move on xOy plane of camera
        float scale_factor = 5.0;
        float dist = scale_factor * delta.y() / visual_window_->height();
        // should not move to focus
        if (dist < camera->focusDist()) {
            camera->translateInRefFrame(dist * camera->direction());
        }
    }
}

void RobotSim::cameraRotateByFocus(const Eigen::Vector2f &screen_pos) {
    std::shared_ptr<Camera> actived_camera = scene_.getActiveCamera();
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    if (auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(actived_camera)) {
        Eigen::Vector2f offset = cur_cursor_pos - prev_cursor_pos;
        Eigen::Vector2f move(offset.x() / visual_window_->width(), -offset.y() / visual_window_->height());
        if (move.norm() < 1e-6)
            return;

        ArcballCameraControl arcball(visual_window_->width(), visual_window_->height());
        arcball.moveCamera(camera.get(), prev_cursor_pos, screen_pos);
    }
}

void RobotSim::openOptionMenu() {
    /// TODO: open popup menu
    // if (menu) {
    //     menu->close();
    // }
    // menu = visual_window->addChildElement<PopupMenu>();
    // menu->addItem("Vertex Mode")
    //     ->addEventHandler<TriggerEvent>(
    //         [this](const TriggerEvent &event) { utils::println("vertex mode"); });
    // menu->addItem("Edge Mode")->addEventHandler<TriggerEvent>([this](const TriggerEvent &event) {
    //     utils::println("edge mode");
    // });
    // menu->addItem("Face Mode")->addEventHandler<TriggerEvent>([this](const TriggerEvent &event) {
    //     utils::println("face mode");
    // });
    // menu->addItem("Normal")->addEventHandler<TriggerEvent>(
    //     [this](const TriggerEvent &event) { utils::println("normal mode"); });
}

void RobotSim::closeOptionMenu() {
    /// TODO: close popup menu
}

void RobotSim::simulatorBegin() { simulation_system_->simulatorBegin(); }

void RobotSim::simulatorEnd() { simulation_system_->simulatorStop(); }

void RobotSim::clearResource() {
    // vernon::render::MaterialLibrary::instance().clearMaterialLibrary();
}

RobotSim::~RobotSim() { clearResource(); }

} // namespace vernon
