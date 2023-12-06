#include "editor.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"
#include "physics_engine/simulator.h"
#include "robotics/urdf_loader.h"
#include "scene.h"

#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

namespace Vernon {

ECS::EntityManager manager;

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
        .transition(BaseState, KeyboardEvent(NoModifier, Key_Y, MousePress), BaseState,
                    [this]() -> bool {
                        // std::cout<<"key y press"<<std::endl;
                        return sim_begin();
                    })
        .transition(BaseState, KeyboardEvent(NoModifier, Key_U, MousePress), BaseState, [this]() -> bool {
            // std::cout<<"key y press"<<std::endl;
            return sim_end();
        });
    WindowHandle glw = buildWindow<Vernon::OpenGLWindow>(-1, "Robot Simulator", 1280, 720);
    Vernon::WindowHandle dock = buildWindow<Vernon::DockWindow>(glw);
    // first window
    Vernon::WindowHandle wd = buildWindow<Vernon::Window>(dock, "Robot Component");
    treeview_handle = buildWindow<TreeView>(wd, "robot");
    Vernon::WindowHandle btn = buildWindow<Vernon::Button>(wd, "Test Button");
    // second window
    Vernon::WindowHandle wd2 = buildWindow<Vernon::Window>(dock, "Window2");
    Vernon::WindowHandle text2 = buildWindow<Vernon::Text>(wd2, "Window2 content");
    // third window
    Vernon::WindowHandle wd3 = buildWindow<Vernon::Window>(dock, "Window3");
    Vernon::WindowHandle text3 = buildWindow<Vernon::Text>(wd3, "Window3 content");
    // fourth window
    Vernon::WindowHandle wd4 = buildWindow<Vernon::Window>(dock, "Window4");
    Vernon::WindowHandle text4 = buildWindow<Vernon::Text>(wd4, "Window4 content");
    finalize(glw);

    float z_near = 0.01;
    float z_far = 1000;
    window = getWindow<OpenGLWindow>(glw).get();
    window->render_pass = [this, text2, z_near, z_far]() {
        ImVec2 currentCurPos = ImGui::GetMousePos();
        getWindow<Text>(text2)->setContent("pos x=" + std::to_string(currentCurPos.x) +
                                           ",pos y=" + std::to_string(currentCurPos.y));
        // opengl setup
        VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
        VernonOpenGLBackend.glEnable(GL_BLEND);
        VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        VernonOpenGLBackend.glEnable(GL_LINE_SMOOTH);
        VernonOpenGLBackend.glEnable(GL_CULL_FACE);
        // render scene
        Vernon::Camera *default_camera = scene->getCamera("Default Viewer");
        dynamic_cast<Vernon::PerspectiveCamera *>(default_camera)
            ->setPerspective(45.0f, window->width(), window->height(), z_near, z_far);
        scene->render();
        manager.getComponent<PhysicsEngine::Kinematics::Skeleton>(robot).render(scene.get());
    };
    window->mouse_callback = [this](const Vernon::MouseEvent &event) {
        // std::cout<<"mouse position"<<event.position()<<std::endl;
        fsm.step<const Eigen::Vector2f &>(event, event.position());
    };
    window->key_callback = [this](const Vernon::KeyboardEvent &event) {
        // std::cout<<"key key="<<event.key()<<std::endl;
        fsm.step(event);
    };
    window->scroll_callback = [this](double xoffset, double yoffset) {
        // fsm.step(event);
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
    // Vernon::Render::RenderPassHandle cubemap_pass =
    //     scene->render_graph.buildPass<Vernon::Render::CubeMapEnvironmentPass>("cubemap_pass", faces);
    Vernon::Render::RenderPassHandle forward_pass =
        scene->render_graph.buildPass<Vernon::Render::ForwardRenderPass, const std::string_view &>("forward_pass");
    // scene->render_graph.addDependency(cubemap_pass, forward_pass);
    scene->render_graph.finalize();
    // add robot
    // scene->robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/littledog/LittleDog.urdf");
    // robots.emplace_back(std::make_shared<Robotics::Robot>(vernon_base_dir +
    // "robotics/models/littledog/LittleDog.urdf"));
    // robots.emplace_back(std::make_shared<Robotics::Robot>(vernon_base_dir +
    // "robotics/models/littledog/ground.urdf")); add model to scene std::shared_ptr<Vernon::Geometry::PolygonMesh>
    // sphere =
    //     std::make_shared<Vernon::Geometry::PolygonMesh>(Vernon::vernon_base_dir + "models/capsule/capsule.obj");
    // sphere->moveCentroid(Eigen::Vector3f(0, 0, 0));
    // sphere->scaleFromCentroid(Eigen::Vector3f(0.4, 0.4, 0.4));
    // std::shared_ptr<Vernon::Geometry::Sphere> sphere = std::make_shared<Vernon::Geometry::Sphere>();
    // scene->AddObject(sphere);
    // loadRobot();
    using Robot =
        ECS::ArcheType<Robotics::Configuration, PhysicsEngine::Kinematics::Skeleton, PhysicsEngine::MultiBody>;
    Robotics::URDFLoader loader(vernon_base_dir + "robotics/models/littledog/LittleDog.urdf");
    robot = manager.createEntity<Robot>();
    PhysicsEngine::Kinematics::Skeleton &skeleton = manager.getComponent<PhysicsEngine::Kinematics::Skeleton>(robot);
    loader >> skeleton;
    int dof = skeleton.degreeOfFreedom();
    PhysicsEngine::MultiBody &multibody = manager.getComponent<PhysicsEngine::MultiBody>(robot);
    multibody.setSkeleton(&skeleton);
    manager.getComponent<Robotics::Configuration>(robot).state_vector.resize(dof);
    manager.getComponent<Robotics::Configuration>(robot).state_vector.setZero();
    Eigen::VectorXf x(2 * dof);
    x.setZero();
    multibody.jointPosition() = x.block(0, 0, dof, 1);
    multibody.jointVelocity() = x.block(dof, 0, dof, 1);
    multibody.updateConfiguration(x.block(0, 0, dof, 1));
}

void recursiveBuildHierarchy(Utils::DirectedGraph<std::string, std::string> &graph, const std::string &link) {
    if (ImGui::TreeNode(("Link: " + link).c_str())) {
        ImGui::TreePop();
    }
    for (auto &node : graph.succ(link)) {
        if (ImGui::TreeNode(("Joint:" + graph.edge(link, node.first)->attr).c_str())) {
            recursiveBuildHierarchy(graph, node.first);
            ImGui::TreePop();
        }
    }
}

void RobotSim::loadRobot() {
    PhysicsEngine::Kinematics::Skeleton &skeleton = scene->robot->skeleton();
    std::shared_ptr<TreeView> tree = getWindow<TreeView>(treeview_handle);
    Utils::DirectedGraph<std::string, std::string> &graph = skeleton.connectGraph();
    tree->update_tree = [this, &graph]() {
        if (ImGui::TreeNode(scene->robot->_name.c_str())) {
            recursiveBuildHierarchy(graph, "world");
            ImGui::TreePop();
        }
    };
}

bool RobotSim::cameraFocusMove(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    if (camera->type == PERSPECTIVE_TYPE) {
        // std::cout<<"screen pos="<<screen_pos<<std::endl;
        // std::cout<<"width="<<window->width()<<std::endl;
        // std::cout<<"height="<<window->height()<<std::endl;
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

bool RobotSim::sim_begin() {
    sim.reset(new PhysicsEngine::PhysicsSimulator());
    sim->setScene(scene.get());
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

RobotSim::~RobotSim() {
    // Vernon::Render::MaterialLibrary::instance().clearMaterialLibrary();
}

} // namespace Vernon