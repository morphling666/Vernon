#include "client.h"
#include "arch/ui_system/dialog.h"
#include "backends/OpenGL/opengl_impl.h"
#include "geometry/arrow.h"
#include "imgui.h"
#include "logger/logger.h"

#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

namespace Vernon {

Client::Client(const std::string &name) : Application(name, 1280, 720), fsm(PickHeroState), _name(name), hero_num(3) {
    UIElementHandle dock_window = buildElement(std::make_shared<DockWindow>());
    UIElementHandle hero_pick_window = buildElement(std::make_shared<OpenGLWindow>("Hero Pick"), dock_window);
    std::shared_ptr<Window> test_window = std::make_shared<Window>("test window");
    test_window->loadImage(Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/skybox/right.jpg");
    UIElementHandle test_handle = buildElement(test_window, dock_window);
    UIElementHandle test2_handle = buildElement(std::make_shared<Window>("test2 window"), dock_window);
    // buildDependency(test2_handle, dock_window);
    // UIElementHandle hero_pick_window = buildElement(std::make_shared<Window>("Hero Pick"));
    std::unordered_map<HeroType, std::shared_ptr<Hero>> heros;
    std::unordered_map<HeroType, UIElementHandle> hero_button;
    heros[SHADOW_FIEND] = std::make_shared<ShadowFiend>();
    heros[EMBER_SPIRIT] = std::make_shared<EmberSpirit>();
    heros[PUDGE] = std::make_shared<Pudge>();

    for (auto it = heros.begin(); it != heros.end(); ++it) {
        HeroType type = it->first;
        hero_button[type] = buildElement(std::make_shared<Button>(heros[type]->name()), hero_pick_window);
        getElement<Button>(hero_button[it->first])->on_click = [type, this]() { fsm.step(PickHeroEvent{_name, type}); };
    }
    _proxy = std::make_unique<ClientProxy>("localhost", 3490);
    if (!_proxy->login(_name)) {
        return;
    }
    _player = std::make_unique<Player>(_name);

    ImGuiWindowFlags window_flags =
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_MenuBar;

    // std::shared_ptr<Window> pick_win = getElement<Window>(hero_pick_window);
    // pick_win->loadImage(Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/skybox/right.jpg");
    std::shared_ptr<OpenGLWindow> pick_win = getElement<OpenGLWindow>(hero_pick_window);
    // pick_win->flags() = window_flags;
    pick_win->render_callback = [this]() {
        VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
        VernonOpenGLBackend.glEnable(GL_BLEND);
        VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        VernonOpenGLBackend.glEnable(GL_LINE_SMOOTH);
        VernonOpenGLBackend.glEnable(GL_CULL_FACE);
        VernonOpenGLBackend.glClearColor(0.3, 0.3, 0.3, 1.0);
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        Vernon::Camera *default_camera = scene->getCamera("Default Viewer");
        float z_near = 0.1f;
        float z_far = 1000.0f;
        int width = main_window->width();
        int height = main_window->height();
        Utils::print("width={}, height={}\n", width, height);
        dynamic_cast<Vernon::PerspectiveCamera *>(default_camera)->setPerspective(45.0f, width, height, z_near, z_far);
        scene->render();
    };
    window = pick_win.get();
    // getWindow<Window>(hero_pick_window)->setWindowFlag(ImGuiWindowFlags_NoScrollbar);
    // init material lib
    Vernon::Render::MaterialLibrary::instance().initMaterialLibrary();
    sceneSetup();
    // define finite state machine
    fsm.transition(PickHeroState, PickHeroEvent{}, PrepareState,
                   [hero_button, this](const PickHeroEvent &event) -> bool {
                       _proxy->pickHero(event.player_name, event.type);
                       _player->pickHero(event.type);
                       cur_cards = _proxy->fetchSkill(event.player_name);
                       for (auto it = hero_button.begin(); it != hero_button.end(); ++it) {
                           if (it->first != event.type) {
                               getElement<UIElement>(it->second)->destroy();
                           }
                       }
                       return true;
                   })
        .transition(PrepareState, PickSkillEvent(), PrepareState,
                    [this](const PickSkillEvent &event) -> bool {
                        _proxy->pickSkill(_name, event.type);
                        return true;
                    })
        .transition(PrepareState, PrepareEndEvent(), FightState,
                    [this](const PrepareEndEvent &event) -> bool { return event.time_out; })
        .transition(FightState, FightEndEvent(), PrepareState,
                    [this](const FightEndEvent &event) -> bool { return event.time_out; })
        .transition(PrepareState, GameEndEvent(), EndGameState,
                    [this](const GameEndEvent &event) -> bool { return event.game_end; });
}

void Client::sceneSetup() {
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
        Eigen::Vector3f(0.0f, 0.2f, 2.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0, 1, 0));
    default_camera->setPerspective(45.0, scene->width(), scene->height(), z_near, z_far);
    scene->addCamera(std::move(default_camera), "Default Viewer");

    scene->setActiveCamera("Default Viewer");
    // setup render pass
    // std::vector<std::string> faces{
    //     Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/posx.jpg",
    //     Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/negx.jpg",
    //     Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/posy.jpg",
    //     Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/negy.jpg",
    //     Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/posz.jpg",
    //     Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/negz.jpg",
    // };
    std::vector<std::string> faces{
        Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/skybox/right.jpg",
        Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/skybox/left.jpg",
        Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/skybox/top.jpg",
        Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/skybox/bottom.jpg",
        Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/skybox/front.jpg",
        Vernon::vernon_base_dir + "assets/models/cubemap/Skybox/skybox/back.jpg",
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

    std::shared_ptr<Geometry::Arrow> arrow = std::make_shared<Geometry::Arrow>();
    scene->addObject(std::make_shared<Geometry::Object>(arrow));
    // std::shared_ptr<Geometry::DoubleArrow> double_arrow = std::make_shared<Geometry::DoubleArrow>();
    // double_arrow->paintColor(Eigen::Vector3f(1,0,0));
    // scene->AddObject(double_arrow);
}

void Client::updateHierarchy() {}

bool Client::cameraPositionMove(Direction dir) {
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

bool Client::cameraFocusMove(const Eigen::Vector2f &screen_pos) {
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

bool Client::cameraViewScale(const Eigen::Vector2f &delta) {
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

void Client::roundBegin() {
    round += 1;
    _proxy->competitionBegin(_name);
}

bool Client::gameStart() {
    // default_render = window->render_pass;
    // in_game = true;
    // float z_near = 0.01;
    // float z_far = 1000;
    // window->render_pass = [z_near, z_far, this]() {
    //     if (in_game) {
    //         default_render();
    //         // render scene
    //         Vernon::Camera *default_camera = scene->getCamera("Default Viewer");

    //         int width = window->getViewPort().frame_size.x();
    //         int height = window->getViewPort().frame_size.y();
    //         dynamic_cast<Vernon::PerspectiveCamera *>(default_camera)->setPerspective(45.0f, width, height, z_near,
    //         z_far); scene->render();
    //     }
    // };
    return true;
}

bool Client::gameEnd() {
    timestamp = 0;
    in_game = false;
    // window->render_pass = default_render;
    return true;
}

void Client::clearResource() { Vernon::Render::MaterialLibrary::instance().clearMaterialLibrary(); }

Client::~Client() { clearResource(); }

} // namespace Vernon
