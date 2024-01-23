#include "editor.h"
#include "arch/ui_system/dialog.h"
#include "imgui.h"
#include "physics_engine/simulator.h"
#include "render/draw.h"

#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

namespace Vernon {

RobotSim::RobotSim() : fsm(BaseState) {
    fsm.transition<const Eigen::Vector2f &>(BaseState, MouseEvent(SuperModifier, LeftButton, MousePress), BaseState,
                                            [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                cur_cursor_pos = screen_pos;
                                                // std::cout<<"cmd left mouse press="<<screen_pos<<std::endl;
                                                return true;
                                            })
        .transition<const Eigen::Vector2f &>(BaseState, MouseEvent(SuperModifier, LeftButton, MouseMove), BaseState,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 // std::cout<<"cmd left mouse move="<<screen_pos<<std::endl;
                                                 return cameraFocusMove(screen_pos);
                                             })
        .transition<const Eigen::Vector2f &>(BaseState, MouseEvent(SuperModifier, LeftButton, MouseRelease), BaseState,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 cur_cursor_pos = screen_pos;
                                                 // std::cout<<"cmd left mouse release="<<screen_pos<<std::endl;
                                                 return true;
                                             })
        .transition<const Eigen::Vector2f &>(BaseState, MouseEvent(NoModifier, NoButton, MouseMove), BaseState,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 // std::cout<<"mouse move="<<screen_pos<<std::endl;
                                                 return true;
                                             })
        .transition<const Eigen::Vector2f &>(
            BaseState, WheelEvent(), BaseState,
            [this](const Eigen::Vector2f &delta) -> bool { return cameraViewScale(delta); })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_W, MousePress), BaseState,
                    [this]() -> bool { return cameraPositionMove(FORWARD); })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_A, MousePress), BaseState,
                    [this]() -> bool { return cameraPositionMove(LEFT); })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_S, MousePress), BaseState,
                    [this]() -> bool { return cameraPositionMove(BACKWARD); })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_D, MousePress), BaseState,
                    [this]() -> bool { return cameraPositionMove(RIGHT); })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_Q, MousePress), BaseState,
                    [this]() -> bool { return cameraPositionMove(UP); })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_E, MousePress), BaseState,
                    [this]() -> bool { return cameraPositionMove(DOWN); })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_Y, MousePress), BaseState,
                    [this]() -> bool { return sim_begin(); })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_U, MousePress), BaseState, [this]() -> bool {
            // std::cout<<"key y press"<<std::endl;
            return sim_end();
        });
    WindowHandle glw = buildWindow<OpenGLWindow>(-1, "Robot Simulator", 1280, 720);
    WindowHandle dock = buildWindow<DockWindow>(glw);
    // WindowHandle text = buildWindow<Text>(glw, "Hello world");
    // first window
    WindowHandle hierarchy_wd = buildWindow<Window>(dock, "Robot Component");
    treeview_handle = buildWindow<TreeView>(hierarchy_wd, "robot");
    // second window
    WindowHandle asset_wd = buildWindow<Window>(dock, "Assets");
    WindowHandle file_browser = buildWindow<FileDialog>(asset_wd, "Browser");
    // third window
    property_wd = buildWindow<Window>(dock, "Property");
    // fourth window
    WindowHandle toolbar_wd = buildWindow<Window>(dock, "ToolBar");
    WindowHandle menu = buildWindow<MenuBar>(toolbar_wd);
    ImGuiWindowFlags window_flags =
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_MenuBar;
    getWindow<Window>(toolbar_wd)->setWindowFlag(window_flags);
    getWindow<Window>(hierarchy_wd)->setWindowFlag(ImGuiWindowFlags_NoScrollbar);
    getWindow<FileDialog>(file_browser)->setSuffix(".urdf;.sdf");
    getWindow<FileDialog>(file_browser)->select_file_handler = [this](const std::string &path) {
        loadRobotDescriptionFile(path);
    };
    finalize(glw);

    float z_near = 0.01;
    float z_far = 1000;
    window = getWindow<OpenGLWindow>(glw).get();
    window->render_pass = [this, z_near, z_far]() {
        // opengl setup
        VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
        VernonOpenGLBackend.glEnable(GL_BLEND);
        VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        VernonOpenGLBackend.glEnable(GL_LINE_SMOOTH);
        VernonOpenGLBackend.glEnable(GL_CULL_FACE);
        // render scene
        Vernon::Camera *default_camera = scene->getCamera("Default Viewer");

        int width = window->getViewPort().frame_size.x();
        int height = window->getViewPort().frame_size.y();
        dynamic_cast<Vernon::PerspectiveCamera *>(default_camera)->setPerspective(45.0f, width, height, z_near, z_far);
        scene->render();
        for (auto &robot : robots) {
            World::currentWorld()->manager()->getComponent<PhysicsEngine::MultiBody>(robot).render_pass.render(
                scene.get());
        }
    };
    window->mouse_callback = [this](const MouseEvent &event) {
        fsm.step<const Eigen::Vector2f &>(event, event.position());
    };
    window->key_callback = [this](const KeyboardEvent &event) { fsm.step(event); };
    window->scroll_callback = [this](const WheelEvent &event) {
        fsm.step<const Eigen::Vector2f &>(event, event.offset());
    };
    // init material lib
    Vernon::Render::MaterialLibrary::instance().initMaterialLibrary();
    sceneSetup();
}

void RobotSim::sceneSetup() {
    // init scene
    scene = std::make_unique<Scene>(window);
    scene->initScene();
    std::unique_ptr<Vernon::PointLight> default_light(
        new Vernon::PointLight(Eigen::Vector3f(10000, 10000, 10000), Eigen::Vector3f(0, -300, 300)));
    scene->AddLight(std::move(default_light));

    float z_near = 0.1f;
    float z_far = 1000.0f;
    // default camera
    std::unique_ptr<Vernon::PerspectiveCamera> default_camera = std::make_unique<Vernon::PerspectiveCamera>(
        Eigen::Vector3f(0.0f, -2.0f, 0.2f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0, 0, 1));
    default_camera->setPerspective(45.0, scene->width(), scene->height(), z_near, z_far);
    scene->addCamera(std::move(default_camera), "Default Viewer");

    scene->setActiveCamera("Default Viewer");
    // setup render pass
    // std::vector<std::string> faces{
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/posx.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/negx.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/posy.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/negy.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/posz.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/negz.jpg",
    // };
    std::vector<std::string> faces{
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/right.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/left.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/top.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/bottom.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/front.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/back.jpg",
    };
    // Render::RenderPassHandle shadow_pass =
    //     scene->render_graph.buildPass<Render::CascadedShadowMapPass>("shadow_pass", 2048, 2048, 1);
    Vernon::Render::RenderPassHandle cubemap_pass =
        scene->render_graph.buildPass<Vernon::Render::CubeMapEnvironmentPass>("cubemap_pass", faces);
    Vernon::Render::RenderPassHandle forward_pass =
        scene->render_graph.buildPass<Vernon::Render::ForwardRenderPass, const std::string_view &>("forward_pass");
    // scene->render_graph.addDependency(shadow_pass, cubemap_pass);
    scene->render_graph.addDependency(cubemap_pass, forward_pass);
    scene->render_graph.finalize();

    // std::shared_ptr<Geometry::Arrow> arrow = std::make_shared<Geometry::Arrow>();
    // scene->AddObject(arrow);
    // std::shared_ptr<Geometry::DoubleArrow> double_arrow = std::make_shared<Geometry::DoubleArrow>();
    // double_arrow->paintColor(Eigen::Vector3f(1,0,0));
    // scene->AddObject(double_arrow);
}

void RobotSim::loadRobotDescriptionFile(const std::string &path) {
    Robotics::RobotSystem system(World::currentWorld()->manager());
    ECS::Entity robot = system.addRobot(path);
    robots.emplace_back(robot);
    PhysicsEngine::Kinematics::Skeleton &skeleton =
        World::currentWorld()->manager()->getComponent<PhysicsEngine::Kinematics::Skeleton>(robot);
    for (auto &link : skeleton.getLinks()) {
        for (auto &geo : link.second->getGeometry()) {
            scene->AddObject(geo);
        }
        // for (auto &cld : link.second->getCollider()) {
        //     scene->AddObject(cld);
        // }
    }
    updateHierarchy();
}

void RobotSim::recursiveBuildHierarchy(PhysicsEngine::Kinematics::Skeleton &skeleton, WindowHandle parent_node,
                                       const std::string &link) {
    std::shared_ptr<TreeView> tree = getWindow<TreeView>(treeview_handle);
    Utils::DirectedGraph<std::string, std::string> &graph = skeleton.connectGraph();
    WindowHandle lk = tree->addTreeNode(parent_node, "Link: " + link);
    tree->getTreeNode(lk)->on_click = [this, &skeleton, link]() {
        destroy(property_wd, false);
        buildWindow<Text>(property_wd, "Link Name: " + link);
        float mass = skeleton.getLinks()[link]->mass();
        buildWindow<SliderFloat>(property_wd, "Link Mass ", mass, 0.0f, 10.f);
        // buildWindow<Text>(property_wd, "Link Mass: " + std::to_string(skeleton.getLinks()[link]->mass()));
    };
    for (auto &node : graph.succ(link)) {
        std::string &joint_name = graph.edge(link, node.first)->attr;
        WindowHandle handle = tree->addTreeNode(parent_node, "Joint:" + joint_name);
        tree->getTreeNode(handle)->on_click = [this, &skeleton, joint_name]() {
            destroy(property_wd, false);
            buildWindow<Text>(property_wd, "Joint Name: " + joint_name);
            buildWindow<Text>(property_wd,
                              "Joint DOF: " + std::to_string(skeleton.getJoints()[joint_name]->degreeOfFreedom()));
        };
        recursiveBuildHierarchy(skeleton, handle, node.first);
    }
}

void RobotSim::updateHierarchy() {
    std::shared_ptr<TreeView> tree = getWindow<TreeView>(treeview_handle);
    // clear chidlren nodes
    destroy(treeview_handle, false);
    for (auto &robot : robots) {
        PhysicsEngine::Kinematics::Skeleton &skeleton =
            World::currentWorld()->manager()->getComponent<PhysicsEngine::Kinematics::Skeleton>(robot);
        Utils::DirectedGraph<std::string, std::string> &graph = skeleton.connectGraph();
        WindowHandle handle = tree->addTreeNode(treeview_handle, skeleton.name());
        tree->getTreeNode(handle)->on_click = [this, &skeleton]() {
            destroy(property_wd, false);
            buildWindow<Text>(property_wd, "Robot Name: " + skeleton.name());
            buildWindow<Text>(property_wd, "Robot DOF: " + std::to_string(skeleton.degreeOfFreedom()));
            buildWindow<Text>(property_wd, "Link Number: " + std::to_string(skeleton.getLinks().size()));
            buildWindow<Text>(property_wd, "Joint Number: " + std::to_string(skeleton.getJoints().size()));
        };
        recursiveBuildHierarchy(skeleton, handle, "world");
    }
}

bool RobotSim::cameraPositionMove(Direction dir) {
    Camera *active_camera = scene->getCamera();
    float move_rate = 0.1;
    Eigen::Vector3f move_vec(0.0, 0.0, 0.0);
    switch (dir) {
    case FORWARD:
        move_vec = move_rate * active_camera->direction;
        break;
    case BACKWARD:
        move_vec = -move_rate * active_camera->direction;
        break;
    case LEFT:
        move_vec = move_rate * active_camera->u;
        break;
    case RIGHT:
        move_vec = -move_rate * active_camera->u;
        break;
    case UP:
        move_vec = move_rate * active_camera->v;
        break;
    case DOWN:
        move_vec = -move_rate * active_camera->v;
        break;
    }
    active_camera->translate(move_vec);
    active_camera->updateViewMatrix();
    // light_transport_coeff.clear();
    // for (auto &obj : objects) {
    //     vector<Vector3f> normals;
    //     vector<Vector3f> vertex;
    //     obj->get_mesh()->getNormal(normals);
    //     obj->get_mesh()->getVertex(vertex);
    //     light_transport_coeff[obj->get_mesh()] =
    //     prt.evalLightTransport(normals, vertex, camera.position);
    // }

    return true;
}

bool RobotSim::cameraFocusMove(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    if (camera->type == PERSPECTIVE_TYPE) {
        Eigen::Vector2f offset = cur_cursor_pos - prev_cursor_pos;
        Eigen::Vector2f move(offset.x() / window->width(), -offset.y() / window->height());
        if (move.norm() < 1e-6)
            return true;

        Eigen::Vector3f focus_ndc = camera->worldSpaceToNDCSpace(camera->focus);
        Eigen::Vector3f prev_ndc_pos;
        prev_ndc_pos.x() = (prev_cursor_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
        prev_ndc_pos.y() = -(prev_cursor_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
        prev_ndc_pos.z() = focus_ndc.z();
        Eigen::Vector3f cur_ndc_pos;
        cur_ndc_pos.x() = (cur_cursor_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
        cur_ndc_pos.y() = -(cur_cursor_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
        cur_ndc_pos.z() = focus_ndc.z();
        // prev current offset as focus offset
        Eigen::Vector3f focus_offset =
            camera->NDCSpaceToWorldSpace(cur_ndc_pos) - camera->NDCSpaceToWorldSpace(prev_ndc_pos);
        Eigen::Vector3f cur_focus = camera->focus + focus_offset;
        camera->direction = (cur_focus - camera->position).normalized();
        float radius = (camera->focus - camera->position).norm();
        camera->focus = camera->position + radius * camera->direction;
        float arc_y = focus_offset.dot(camera->v.normalized());
        float arc_x = focus_offset.dot(camera->u.normalized());
        float angle_y = arc_y / radius;
        float angle_x = arc_x / radius;
        camera->v = (camera->up - camera->up.dot(camera->direction) * camera->direction).normalized();
        camera->u = camera->v.cross(camera->direction);
        camera->updateViewMatrix();
    }
    return true;
}

bool RobotSim::cameraViewScale(const Eigen::Vector2f &delta) {
    Camera *camera = scene->getCamera();
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        float scale_factor = 1.0;
        scale_factor = 1.0 + delta.y() / 1000.0;
        if (scale_factor <= 0.1)
            scale_factor = 0.1;
        camera->setScaleFactor(scale_factor);
    } else if (camera->type == PERSPECTIVE_TYPE) { // move on xOy plane of camera
        // camera->moveOnPlane(Eigen::Vector2f(delta.x() / window->width(), delta.y() / window->height()));
        float dist = delta.y() / window->height();
        float focus_dist = (camera->focus - camera->position).norm();
        if (dist < focus_dist) {
            camera->position += dist * camera->direction;
            camera->rotation.setIdentity();
            camera->v = (camera->up - camera->up.dot(camera->direction) * camera->direction).normalized();
            camera->u = camera->v.cross(camera->direction);
            camera->updateViewMatrix();
        }
    }
    return true;
}

bool RobotSim::sim_begin() {
    sim.reset(new PhysicsEngine::PhysicsSimulator());
    for (auto &robot : robots) {
        PhysicsEngine::MultiBody &multibody =
            World::currentWorld()->manager()->getComponent<PhysicsEngine::MultiBody>(robot);
        sim->addMultibody(&multibody);
    }
    default_render = window->render_pass;
    in_sim = true;
    window->render_pass = [this]() {
        if (in_sim) {
            auto prev = std::chrono::steady_clock::now();
            sim->update();
            default_render();
            auto after = std::chrono::steady_clock::now();
            auto ms_prev = std::chrono::duration_cast<std::chrono::milliseconds>(prev.time_since_epoch());
            auto ms_after = std::chrono::duration_cast<std::chrono::milliseconds>(after.time_since_epoch());
            while (ms_after.count() - ms_prev.count() < _time_step) {
                after = std::chrono::steady_clock::now();
                ms_after = std::chrono::duration_cast<std::chrono::milliseconds>(after.time_since_epoch());
            }
            timestamp += _time_step;
        }
    };
    return true;
}

bool RobotSim::sim_end() {
    timestamp = 0;
    in_sim = false;
    window->render_pass = default_render;
    return true;
}

void RobotSim::clearResource() {
    for (auto &robot : robots) {
        World::currentWorld()->manager()->deleteEntity(robot);
    }
    Vernon::Render::MaterialLibrary::instance().clearMaterialLibrary();
}

RobotSim::~RobotSim() { clearResource(); }

} // namespace Vernon