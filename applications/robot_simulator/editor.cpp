#include "editor.h"
#include "arch/ui_system/dialog.h"
#include "geometry/surface_mesh/box_mesh.h"
#include "geometry/surface_mesh/capsule_mesh.h"
#include "geometry/surface_mesh/cylinder_mesh.h"
#include "geometry/surface_mesh/plane_mesh.h"
#include "geometry/surface_mesh/sphere_mesh.h"
#include "imgui.h"
#include "logger/logger.h"
#include "physics_engine/particle.h"
#include "physics_engine/rigid_body.h"
#include "physics_engine/simulator.h"
#include "render/pass/bloom.h"
#include "render/pass/deferred_shading.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"
#include "scene/importer.h"
#include "scene/object_loader.h"
// #include "render/pass/forward_shading.h"
#include "quadruped/little_dog.h"
#include "render/pass/ssao.h"
#include "scene/gltf.h"

#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

namespace vernon {

SceneSystem::SceneSystem() : scene(std::make_unique<Scene>()) {
    scene->initScene();

    std::shared_ptr<DirectionalLight> sun_light =
        std::make_shared<DirectionalLight>(Eigen::Vector3f(0, 1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene->addLight(sun_light);
    // scene->addLight(std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(0.5, 0.5, 0.5)));
    // scene->addLight(std::make_shared<PointLight>(Eigen::Vector3f(10, 10, 10), Eigen::Vector3f(2, 2, 2)));
    // scene->addLight(std::make_shared<PointLight>(Eigen::Vector3f(-10, 10, 10), Eigen::Vector3f(2, 2, 2)));
    // scene->addLight(std::make_shared<SpotLight>(Eigen::Vector3f(0, 30, 30), Eigen::Vector3f(0, -1, -1),
    //                                             Eigen::Vector3f(100, 100, 100), PI / 6, PI / 3));
    // scene->addLight(std::make_shared<PointLight>(Eigen::Vector3f(0, 30, 30), Eigen::Vector3f(100, 100, 100)));

    float z_near = 0.1f;
    float z_far = 1000.0f;
    // default camera
    // auto default_camera = std::make_shared<PerspectiveCamera>(Eigen::Vector3f(0.0f, 2.0f, 6.0f),
    //                                                           Eigen::Vector3f(0, 1.0f, 0), Eigen::Vector3f(0, 1, 0));
    auto default_camera = std::make_shared<PerspectiveCamera>(Eigen::Vector3f(0.0f, -2.0f, 0.0f),
                                                              Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 0, 1));
    default_camera->setPerspective(45.0, scene->width(), scene->height(), z_near, z_far);
    CameraId id = scene->addCamera(default_camera);
    scene->activeCameraById(id);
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
    auto *cubemap_pass = scene->buildRenderPass<render::CubeMapEnvironmentPass>(scene->renderContext(), faces);
    // std::shared_ptr<render::BloomPass> bloom_pass = render_graph.buildPass<render::BloomPass>(2048, 2048, 2);
    // forward pass, shadow pass + cubmap pass shading pass
    // shading_pass = scene->buildRenderPass<render::ForwardShading>(scene->renderContext(), scene->meshPass());
    // shadow_pass = scene->buildRenderPass<render::CascadedShadowMapPass>(scene->renderContext(), scene->meshPass(),
    //                                                                     sun_light, 2048, 2048);
    shadow_pass = scene->buildRenderPass<render::ShadowMapPass>(scene->renderContext(), sun_light.get(),
                                                                scene->getMeshPass(), 2048, 2048);
    shading_pass = scene->buildRenderPass<render::ForwardPass>(
        scene->renderContext(), scene->getMeshPass(), shadow_pass->lightVPPort(), shadow_pass->shadowMapPort());
    // shading_pass = scene->buildRenderPass<render::ForwardPass>(scene->renderContext(), scene->getMeshPass());
    // std::shared_ptr<render::GeometryPass> gbuffer_pass =
    //     render_graph.buildPass<render::GeometryPass>(scene->renderContext(), shadow_pass, shading_pass);
    // std::shared_ptr<render::LightingPass> light_pass =
    //     render_graph.buildPass<render::LightingPass>(scene->renderContext(), gbuffer_pass, scene->framebuffer());
    // std::shared_ptr<render::SSAOPass> ao_pass = render_graph.buildPass<render::SSAOPass>(gbuffer_pass);
    cubemap_pass->prolog = [this]() {
        // after shadow pass, bind default framebuffer for cubemap pass and shading pass
        const render::FrameBuffer &framebuffer = scene->framebuffer();
        VernonOpenGLBackend.glViewport(0, 0, framebuffer.width(), framebuffer.height());
        framebuffer.bind();
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };
    scene->addDependency(shadow_pass, cubemap_pass);
    // scene->addDependency(cubemap_pass, shading_pass);
    scene->addDependency(cubemap_pass, shading_pass);
}

void SceneSystem::fixedUpdate() {}

void SceneSystem::update() { scene->render(); }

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

RobotSim::RobotSim() : Application("Vernon", 1280, 720), fsm(BaseState) {
    // imgui ini config setup
    setupIniConfig(IniConfig{vernon_base_dir + "../applications/robot_simulator/imgui.ini"});
    // fsm setup
    // clang-format off
    fsm.transition<MouseEvent>(BaseState, [this](const MouseEvent &event) {
        // handle mouse event in base state
        return mouseEventHandler(event);
    }).transition<WheelEvent>(BaseState, [this](const WheelEvent &event) {
        cameraViewScale(event.offset());
        return BaseState;
    }).transition<KeyboardEvent>(BaseState, [this](const KeyboardEvent &event) {
        // handle keyboard event in base state
        return keyboardEventHandler(event);
    }).transition<KeyboardEvent>(InSimState, [this](const KeyboardEvent &event) {
        if (event.action() == KeyPress) {
            switch (event.key()) {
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
    UIElementHandle dock_space = buildDockSpace();
    // visualized window
    visual_window = std::make_shared<Window>("Visualizer");
    UIElementHandle hero_pick_window = buildWindow(visual_window, dock_space);
    visual_window->hideTabBar() = true;

    // hierarchy window
    std::shared_ptr<Window> hierarchy_wd = std::make_shared<Window>("Scene Hierarchy");
    hierarchy_wd->flags() = ImGuiWindowFlags_NoScrollbar;
    buildWindow(hierarchy_wd, dock_space);
    // scene hierarchy
    treeview = std::make_shared<TreeView>("robot");
    hierarchy_wd->buildChildElement(treeview);

    // assets window
    std::shared_ptr<Window> asset_wd = std::make_shared<Window>("Assets");
    buildWindow(asset_wd, dock_space);

    std::shared_ptr<FileDialog> file_browser = std::make_shared<FileDialog>("Browser");
    asset_wd->buildChildElement(file_browser);
    file_browser->setSuffix(".obj;.gltf;.urdf;.sdf");
    file_browser->select_file_handler = [this](const std::string &path) {
        loadRobotDescriptionFile(path);
        // loadRobotDescriptionFile(vernon_base_dir + "../frontend/python/examples/riolu/assets/urdf/riolu_merge.urdf");
    };

    // property window
    std::shared_ptr<Window> property_wd = std::make_shared<Window>("Property");
    buildWindow(property_wd, dock_space);

    // toolbar window
    std::shared_ptr<Window> toolbar_wd = std::make_shared<Window>("ToolBar");
    buildWindow(toolbar_wd, dock_space);
    toolbar_wd->hideTabBar() = true;

    std::shared_ptr<MenuBar> menu_bar = std::make_shared<MenuBar>();
    std::shared_ptr<Menu> file_menu = menu_bar->addMenu("File");
    file_menu->addItem("Open", "Ctrl+0");
    file_menu->addItem("Save", "Ctrl+S");
    file_menu->addItem("Save as");

    std::shared_ptr<Menu> edit_menu = menu_bar->addMenu("Edit");
    std::shared_ptr<Menu> view_menu = menu_bar->addMenu("View");
    std::shared_ptr<Menu> help_menu = menu_bar->addMenu("Help");
    help_menu->addItem("Version");

    toolbar_wd->buildChildElement(menu_bar);

    toolbar_wd->flags() = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_MenuBar;

    // setup scene
    sceneSetup();

    // update hierachy window
    updateHierarchy();
}

void RobotSim::sceneSetup() {
    // build system graph
    scene_system = system_graph.addSystem<SceneSystem>();
    scene = scene_system->getScene();
    simulation_system = system_graph.addSystem<SimulationSystem>(scene);
    // make scene system update after simulation system
    system_graph.addDependency(simulation_system, scene_system);
    // std::shared_ptr<Object> obj = std::make_shared<Object>("Basic");
    // obj->addGeometry<geometry::BoxMesh>();
    // obj->addGeometry<geometry::SphereSurfaceMesh>();
    // obj->addGeometry<geometry::CapsuleMesh>(0.2, 1.0);
    // obj->addGeometry<geometry::PlaneMesh>(1.0, 1.0, 4, 4);
    // scene->addObject(obj);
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
    visual_window->addMouseEventHandler([this](const MouseEvent &event) { fsm.step<MouseEvent>(event); });
    visual_window->addKeyboardEventHandler([this](const KeyboardEvent &event) { fsm.step<KeyboardEvent>(event); });
    visual_window->addWheelEventHandler([this](const WheelEvent &event) { fsm.step<WheelEvent>(event); });

    visual_window->addEventHandler<ResizeEvent>([this](const ResizeEvent &event) {
        float width = event.new_size.x();
        float height = event.new_size.y();
        auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene->getActiveCamera());
        camera->setPerspective(45, width, height, camera->zNear(), camera->zFar());
        Eigen::Vector2f resolution = event.new_size.cwiseProduct(dpi());
        scene->resize(resolution.x(), resolution.y());
        // gbuffer_pass->resize(resolution.x(), resolution.y());
        // ao_pass->resize(resolution.x(), resolution.y());
    });
    VisualEffect &win_visual = visual_window->styleSheet().visual;

    // display framebuffer texture
    win_visual.addVisualCallback([this](const Painter &painter) {
        Rectangle rect;
        rect.uv_min = Eigen::Vector2f(0, 1);
        rect.uv_max = Eigen::Vector2f(1, 0);
        painter.fillRectImage(rect, scene->framebuffer().texture(GL_COLOR_ATTACHMENT0));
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
        painter.fillRectText(text_rect, utils::format("fps: {}", fps()));
    });
}

void RobotSim::loadRobotDescriptionFile(const std::string &path) {
    // simulation_system->loadRobotDescriptionFile(path);
    // updateHierarchy();
    loadProject();
}

void RobotSim::loadSceneDescriptionFile(const std::string &path) {
    // load gltf scene
    GLTF gltf;
    std::string scene_path = vernon_base_dir + "assets/models/cave/cave.gltf";
    // std::string scene_path = vernon_base_dir + "assets/models/black_dragon_gltf/scene.gltf";
    // std::string scene_path = vernon_base_dir + "assets/models/skull_salazar_downloadable/scene.gltf";
    gltf.loadGLTF(scene_path);
    gltf.addToScene(scene);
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
        scene->addObject(obj);
    }
}

void RobotSim::loadProject() {
    auto little_dog = std::make_shared<LittleDog>();
    scene->addObject(little_dog);
    // add plane as ground
    std::shared_ptr<Object> ground = std::make_shared<Object>("ground");
    auto plane = std::make_shared<DeformableMesh>();
    PlaneMeshCreator plane_creator(10, 10);
    plane_creator.build(plane.get());

    auto *plane_comp = ground->addGeometryComponent<DeformableMeshComponent>();
    plane_comp->setMesh(plane);
    plane_comp->rotate(M_PI / 2, Eigen::Vector3f(1, 0, 0), utils::Transform3f::ImplUpdate);
    plane_comp->translate(Eigen::Vector3f(0, 0, -0.146), utils::Transform3f::FrameUpdate);
    auto cld = std::make_shared<BoxCollider3f>(Eigen::Vector3f(10, 10, 4), Eigen::Vector3f(0, 0, -2.146));
    auto *cld_comp = ground->addColliderComponent<BoxColliderComponent<float, 3>>();
    cld_comp->setCollider(cld);
    // auto *rigid_body = ground->setPhysicsMaterial<physics::RigidBody>(ground.get());
    auto *particle = ground->setPhysicsMaterial<physics::Particle>(ground.get());
    auto tile = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
    tile.sharedWrite()->setDiffuseMap(vernon_base_dir + "assets/models/cube/checker.png");
    plane_comp->setMaterial(tile);
    // // collidable but no update
    ground->freeze() = true;

    scene->addObject(ground);
    simulation_system->addRobot(little_dog.get());
    updateHierarchy();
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
        break;
    }
    case BasicObjectType::MeshSphere: {
        SphereMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto sphere = std::make_shared<DeformableMesh>();
        creator.build(sphere.get());
        comp->setMesh(sphere);
        break;
    }
    // case BasicObjectType::MeshCone:
    //     object = std::make_shared<Object>();
    //     object->addGeometry<geometry::Cone>();
    //     break;
    case BasicObjectType::MeshCube: {
        BoxMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto box = std::make_shared<DeformableMesh>();
        creator.build(box.get());
        comp->setMesh(box);
        break;
    }
    case BasicObjectType::MeshCylinder: {
        CylinderMeshCreator creator;
        auto *comp = object->addGeometryComponent<DeformableMeshComponent>();
        auto cylinder = std::make_shared<DeformableMesh>();
        creator.build(cylinder.get());
        comp->setMesh(cylinder);
        break;
    }
    default:
        break;
    }
    if (object->geometries().size()) {
        scene->addObject(object);
    }
}

void RobotSim::recursiveBuildHierarchy(physics::kinematics::Skeleton &skeleton, UIElementHandle parent_node,
                                       const std::string &link) {
    // std::shared_ptr<TreeView> tree = getWindow<TreeView>(treeview_handle);
    // utils::DirectedGraph<std::string, std::string> &graph = skeleton.connectGraph();
    // UIElementHandle lk = tree->addTreeNode(parent_node, "Link: " + link);
    // tree->getTreeNode(lk)->on_click = [this, &skeleton, link]() {
    //     destroy(property_wd, false);
    //     buildWindow<Text>(property_wd, "Link Name: " + link);
    //     float mass = skeleton.getLinks()[link]->mass();
    //     buildWindow<SliderFloat>(property_wd, "Link Mass ", mass, 0.0f, 10.f);
    //     // buildWindow<Text>(property_wd, "Link Mass: " + std::to_string(skeleton.getLinks()[link]->mass()));
    // };
    // for (auto &node : graph.succ(link)) {
    //     std::string &joint_name = graph.edge(link, node.first)->attr;
    //     UIElementHandle handle = tree->addTreeNode(parent_node, "Joint:" + joint_name);
    //     tree->getTreeNode(handle)->on_click = [this, &skeleton, joint_name]() {
    //         destroy(property_wd, false);
    //         buildWindow<Text>(property_wd, "Joint Name: " + joint_name);
    //         buildWindow<Text>(property_wd,
    //                           "Joint DOF: " + std::to_string(skeleton.getJoints()[joint_name]->degreeOfFreedom()));
    //     };
    //     recursiveBuildHierarchy(skeleton, handle, node.first);
    // }
}

void RobotSim::recursiveBuildHierarchy(const Object *obj, const std::shared_ptr<TreeNode> &parent_node) {
    for (auto &child : obj->children()) {
        if (auto c = dynamic_cast<Object *>(child)) {
            std::shared_ptr<TreeNode> node = parent_node->addNode(c->name());
            recursiveBuildHierarchy(c, node);
        }
        // else if (auto c = dynamic_cast<geometry::PolygonMesh *>(child)) {
        //     UIElementHandle handle = treeview->addTreeNode(parent_node, c->name());
        // }
    }
}

void RobotSim::updateHierarchy() {
    // clear chidlren nodes
    treeview->clear();
    for (auto &obj : scene->getRootObjects()) {
        std::shared_ptr<TreeNode> node = treeview->root()->addNode(obj->name());
        recursiveBuildHierarchy(obj.get(), node);
    }
    // for (auto &robot : robots) {
    //     physics::kinematics::Skeleton &skeleton =
    //         World::currentWorld()->manager()->getComponent<physics::kinematics::Skeleton>(robot);
    //     utils::DirectedGraph<std::string, std::string> &graph = skeleton.connectGraph();
    //     UIElementHandle handle = tree->addTreeNode(treeview_handle, skeleton.name());
    //     tree->getTreeNode(handle)->on_click = [this, &skeleton]() {
    //         destroy(property_wd, false);
    //         buildWindow<Text>(property_wd, "Robot Name: " + skeleton.name());
    //         buildWindow<Text>(property_wd, "Robot DOF: " + std::to_string(skeleton.degreeOfFreedom()));
    //         buildWindow<Text>(property_wd, "Link Number: " + std::to_string(skeleton.getLinks().size()));
    //         buildWindow<Text>(property_wd, "Joint Number: " + std::to_string(skeleton.getJoints().size()));
    //     };
    //     recursiveBuildHierarchy(skeleton, handle, "world");
    // }
}

RobotSimState RobotSim::mouseEventHandler(const MouseEvent &event) {
    if (event.buttons() == LeftButton) {
        if (event.modifiers() == ControlModifier) {
            if (event.action() == MousePress) {
                cur_cursor_pos = event.position();
                return BaseState;
            } else if (event.action() == MouseMove) {
                cameraFocusMove(event.position());
                return BaseState;
            } else if (event.action() == MouseRelease) {
                cur_cursor_pos = event.position();
                return BaseState;
            }
        } else if (event.modifiers() == ShiftModifier) {
            if (event.action() == MousePress) {
                cur_cursor_pos = event.position();
                addToSelectObject(event.position());
                return BaseState;
            } else if (event.action() == MouseMove) {
                cur_cursor_pos = event.position();
                return BaseState;
            } else if (event.action() == MouseRelease) {
                cur_cursor_pos = event.position();
                return BaseState;
            }
        } else {
            // select object
            if (event.action() == MousePress) {
                cur_cursor_pos = event.position();
                return BaseState;
            } else if (event.action() == MouseMove) {
                // nothing
                selectObject(event.position());
                return BaseState;
            } else if (event.action() == MouseRelease) {
                cur_cursor_pos = event.position();
                return BaseState;
            }
        }
    } else if (event.buttons() == RightButton) {
        if (event.modifiers() == ControlModifier) {
            // nothing
        } else if (event.modifiers() == NoModifier) {
            if (event.action() == MousePress) {
                cur_cursor_pos = event.position();
                return BaseState;
            } else if (event.action() == MouseMove) {
                cameraRotateByFocus(event.position());
                return BaseState;
            } else if (event.action() == MouseRelease) {
                cur_cursor_pos = event.position();
                return BaseState;
            }
        }
    } else {
        // No Button
        if (event.modifiers() == NoModifier) {
            return BaseState;
        }
    }
    return BaseState;
}

RobotSimState RobotSim::keyboardEventHandler(const KeyboardEvent &event) {
    if (event.action() == KeyPress) {
        switch (event.key()) {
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
    } else if (event.action() == KeyRelease) {
        switch (event.key()) {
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
    // auto &camera = scene->getActiveCamera();
    // Eigen::Vector3f ndc_pos;
    // ndc_pos.x() = (screen_pos.x() - (visual_window->width() >> 1)) / (visual_window->width() >> 1);
    // ndc_pos.y() = -(screen_pos.y() - (visual_window->height() >> 1)) / (visual_window->height() >> 1);
    // ndc_pos.z() = 1.0f;
    // Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    // Eigen::Vector3f dir = (position - camera->position()).normalized();

    // geometry::Ray3f ray{camera->position(), dir};
    // if (camera->type() == CameraType::ORTHOGRAPHIC_TYPE) {
    //     ray.position = position - camera->zFar() * camera->direction();
    //     ray.direction = camera->direction();
    // }

    // ObjectIntersection intersection;
    // scene->rayIntersect(ray, intersection);
    // // clear selected group
    // selected_objects.clear();
    // if (intersection.is_hit) {
    //     // add to selected group
    //     selected_objects.insert(intersection.object);
    // }
}

void RobotSim::addToSelectObject(const Eigen::Vector2f &screen_pos) {
    // auto &camera = scene->getActiveCamera();
    // Eigen::Vector3f ndc_pos;
    // ndc_pos.x() = (screen_pos.x() - (visual_window->width() >> 1)) / (visual_window->width() >> 1);
    // ndc_pos.y() = -(screen_pos.y() - (visual_window->height() >> 1)) / (visual_window->height() >> 1);
    // ndc_pos.z() = 1.0f;
    // Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    // Eigen::Vector3f dir = (position - camera->position()).normalized();

    // geometry::Ray3f ray{camera->position(), dir};
    // if (camera->type() == CameraType::ORTHOGRAPHIC_TYPE) {
    //     ray.position = position - camera->zFar() * camera->direction();
    //     ray.direction = camera->direction();
    // }

    // ObjectIntersection intersection;
    // scene->rayIntersect(ray, intersection);
    // if (intersection.is_hit) {
    //     // append to selected group
    //     selected_objects.insert(intersection.object);
    // }
}

void RobotSim::cameraPositionMove(Direction dir) {
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    float move_rate = 0.01;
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
    camera->translate(move_vec);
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
    std::shared_ptr<Camera> actived_camera = scene->getActiveCamera();
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    if (auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(actived_camera)) {
        Eigen::Vector2f offset = cur_cursor_pos - prev_cursor_pos;
        Eigen::Vector2f move(offset.x() / visual_window->width(), -offset.y() / visual_window->height());
        if (move.norm() < 1e-6)
            return;

        Eigen::Vector3f focus_ndc = camera->worldSpaceToNDCSpace(camera->focus());
        Eigen::Vector3f prev_ndc_pos;
        prev_ndc_pos.x() = (prev_cursor_pos.x() - (visual_window->width() >> 1)) / (visual_window->width() >> 1);
        prev_ndc_pos.y() = -(prev_cursor_pos.y() - (visual_window->height() >> 1)) / (visual_window->height() >> 1);
        prev_ndc_pos.z() = focus_ndc.z();
        Eigen::Vector3f cur_ndc_pos;
        cur_ndc_pos.x() = (cur_cursor_pos.x() - (visual_window->width() >> 1)) / (visual_window->width() >> 1);
        cur_ndc_pos.y() = -(cur_cursor_pos.y() - (visual_window->height() >> 1)) / (visual_window->height() >> 1);
        cur_ndc_pos.z() = focus_ndc.z();
        // prev current offset as focus offset
        Eigen::Vector3f focus_offset =
            camera->NDCSpaceToWorldSpace(cur_ndc_pos) - camera->NDCSpaceToWorldSpace(prev_ndc_pos);

        camera->rotateFocusByPosition(focus_offset);
    }
}

void RobotSim::cameraViewScale(const Eigen::Vector2f &delta) {
    std::shared_ptr<Camera> actived_camera = scene->getActiveCamera();
    if (auto camera = std::dynamic_pointer_cast<OrthographicCamera>(actived_camera)) {
        float scale_factor = 1.0;
        scale_factor = 1.0 + delta.y() / 1000.0;
        if (scale_factor <= 0.1)
            scale_factor = 0.1;
        camera->setScaleFactor(scale_factor);
    } else if (auto camera =
                   std::dynamic_pointer_cast<PerspectiveCamera>(actived_camera)) { // move on xOy plane of camera
        float scale_factor = 5.0;
        float dist = scale_factor * delta.y() / visual_window->height();
        float focus_dist = (camera->focus() - camera->position()).norm();
        // should not move to focus
        if (dist < focus_dist) {
            camera->translatePosition(dist * camera->direction());
        }
    }
}

void RobotSim::cameraRotateByFocus(const Eigen::Vector2f &screen_pos) {
    std::shared_ptr<Camera> actived_camera = scene->getActiveCamera();
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    if (auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(actived_camera)) {
        Eigen::Vector2f offset = cur_cursor_pos - prev_cursor_pos;
        Eigen::Vector2f move(offset.x() / visual_window->width(), -offset.y() / visual_window->height());
        if (move.norm() < 1e-6)
            return;

        Eigen::Vector3f focus_ndc = camera->worldSpaceToNDCSpace(camera->focus());
        Eigen::Vector3f prev_ndc_pos;
        prev_ndc_pos.x() = (prev_cursor_pos.x() - (visual_window->width() >> 1)) / (visual_window->width() >> 1);
        prev_ndc_pos.y() = -(prev_cursor_pos.y() - (visual_window->height() >> 1)) / (visual_window->height() >> 1);
        prev_ndc_pos.z() = focus_ndc.z();
        Eigen::Vector3f cur_ndc_pos;
        cur_ndc_pos.x() = (cur_cursor_pos.x() - (visual_window->width() >> 1)) / (visual_window->width() >> 1);
        cur_ndc_pos.y() = -(cur_cursor_pos.y() - (visual_window->height() >> 1)) / (visual_window->height() >> 1);
        cur_ndc_pos.z() = focus_ndc.z();
        // prev current offset as focus offset
        Eigen::Vector3f world_offset =
            camera->NDCSpaceToWorldSpace(cur_ndc_pos) - camera->NDCSpaceToWorldSpace(prev_ndc_pos);
        camera->rotatePositionByFocus(world_offset);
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

void RobotSim::simulatorBegin() { simulation_system->simulatorBegin(); }

void RobotSim::simulatorEnd() { simulation_system->simulatorStop(); }

void RobotSim::clearResource() {
    // vernon::render::MaterialLibrary::instance().clearMaterialLibrary();
}

RobotSim::~RobotSim() { clearResource(); }

} // namespace vernon
