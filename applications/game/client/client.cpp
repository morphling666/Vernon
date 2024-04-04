#include "client.h"
#include "backends/OpenGL/opengl_impl.h"
#include "imgui.h"
#include "logger/logger.h"

#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
namespace Vernon {

// void scene_test() {
// test code to display video
// std::string video_path =
// "/Users/yuanxinyu/Computer_Graphics/GAMES202/homework5/examples/pink-room/reference/pinkroom-result.mp4";
// std::shared_ptr<cv::VideoCapture> capure = std::make_shared<cv::VideoCapture>(video_path);
// std::shared_ptr<Render::Texture2D> tex = std::make_shared<Render::Texture2D>();
// pick_win->addEventHandler<PaintEvent>([pick_win, tex, capure, video_path, this](const PaintEvent &event) {
//     cv::Mat frame;
//     if (capure->read(frame)) {
//         tex->createTexture(frame);
//         double frame_count = capure->get(cv::CAP_PROP_FRAME_COUNT);
//         double duration = capure->get(cv::CAP_PROP_POS_MSEC);
//         Utils::println("frame count={}, duration={}", frame_count, duration);
//         Painter painter;
//         painter.fillRectImage(Rectangle(pick_win->globalPosition(), pick_win->globalPosition() +
//         pick_win->size()), *tex);
//     } else {
//         capure->release();
//         capure->open(video_path);
//     }
// });
// pick_win->flags() = window_flags;
// pick_win->render_callback = [this]() {
//     VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
//     VernonOpenGLBackend.glEnable(GL_BLEND);
//     VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
//     VernonOpenGLBackend.glEnable(GL_LINE_SMOOTH);
//     VernonOpenGLBackend.glEnable(GL_CULL_FACE);
//     VernonOpenGLBackend.glClearColor(0.3, 0.3, 0.3, 1.0);
//     VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
//     Vernon::Camera *default_camera = scene->getCamera("Default Viewer");
//     float z_near = 0.1f;
//     float z_far = 1000.0f;
//     // Utils::print("width={}, height={}\n", width, height);
//     dynamic_cast<Vernon::PerspectiveCamera *>(default_camera)->setPerspective(45.0f, width(), height(), z_near,
//     z_far); scene->render();
// };
// window = pick_win.get();
// getWindow<Window>(hero_pick_window)->setWindowFlag(ImGuiWindowFlags_NoScrollbar);
// init material lib
// Vernon::Render::MaterialLibrary::instance().initMaterialLibrary();
// sceneSetup();
// }

Client::Client(const std::string &name) : Application(name, 1280, 720), fsm(PickHeroState), _name(name), hero_num(3) {
    assets_base_dir = "/Users/yuanxinyu/Vernon/applications/game/assets/";
    UIElementHandle dock_space = buildDockSpace();
    // hero pick window
    std::shared_ptr<Window> pick_win = std::make_shared<Window>("Hero Pick");
    UIElementHandle hero_pick_window = buildWindow(pick_win, dock_space);

    mouse_cursor.loadImage(assets_base_dir + "cursor/cursor.png");
    // header display round and round time remaining
    std::shared_ptr<Image> header_elem = std::make_shared<Image>(assets_base_dir + "header.png");
    pick_win->buildChildElement(header_elem);
    header_elem->styleSheet().position = Eigen::Vector2f(0.4, 0.0);
    header_elem->styleSheet().size = Eigen::Vector2f(0.2, 0.08);
    header_hint = Utils::format("Round {} {} Pick Hero", round, timestamp);
    header_elem->addEventHandler<PaintEvent>([header_elem, this](const PaintEvent &event) {
        Painter painter;
        Eigen::Vector2f start_pos = header_elem->globalPosition();
        start_pos.x() += 0.25 * header_elem->size().x();
        start_pos.y() += 0.25 * header_elem->size().y();
        Rectangle rect(start_pos, header_elem->globalPosition() + header_elem->size());
        painter.fillRectText(rect, header_hint);
    });

    std::shared_ptr<Text> text_elem = std::make_shared<Text>("Skill Genres appear in this game");
    pick_win->buildChildElement(text_elem);
    text_elem->styleSheet().position = Eigen::Vector2f(0.42, 0.2);

    std::unordered_map<HeroType, std::shared_ptr<Hero>> heros;
    std::unordered_map<HeroType, std::string> heros_img;
    std::unordered_map<HeroType, UIElementHandle> hero_button;
    // hero image path
    heros[SHADOW_FIEND] = std::make_shared<ShadowFiend>();
    heros[EMBER_SPIRIT] = std::make_shared<EmberSpirit>();
    heros[PUDGE] = std::make_shared<Pudge>();
    heros_img[SHADOW_FIEND] = assets_base_dir + "hero/juggernaut_full.png";
    heros_img[EMBER_SPIRIT] = assets_base_dir + "hero/ember_spirit_full.png";
    heros_img[PUDGE] = assets_base_dir + "hero/pudge_full.png";
    // genre image path
    genre_img_path[SkillGenreType::ATTACK] = assets_base_dir + "genre/attack_style.png";
    genre_img_path[SkillGenreType::AVOID] = assets_base_dir + "genre/avoid_style.png";
    genre_img_path[SkillGenreType::RESTORE] = assets_base_dir + "genre/reveal_style.png";
    genre_img_path[SkillGenreType::SHIELD] = assets_base_dir + "genre/protect_style.png";
    genre_img_path[SkillGenreType::ANGER] = assets_base_dir + "genre/fire_style.png";
    genre_img_path[SkillGenreType::FROST] = assets_base_dir + "genre/freeze_style.png";
    genre_img_path[SkillGenreType::GUARD] = assets_base_dir + "genre/ball_style.png";
    genre_img_path[SkillGenreType::POISON] = assets_base_dir + "genre/poison_style_not.png";
    genre_img_path[SkillGenreType::STRENGTH] = assets_base_dir + "genre/health_style_not.png";
    genre_img_path[SkillGenreType::CRITICAL_HIT] = assets_base_dir + "genre/critical_hit_style_not.png";
    genre_img_path[SkillGenreType::ARCANE] = assets_base_dir + "genre/big_style.png";
    genre_img_path[SkillGenreType::PENETRATE] = assets_base_dir + "genre/hurt_style.png";
    // avart image
    Render::Texture2D texture;
    texture.createTexture(assets_base_dir + "avatar_frame.png", GL_RGBA, GL_UNSIGNED_BYTE);
    // genius image
    Render::Texture2D genius_texture;
    genius_texture.createTexture(assets_base_dir + "genius.png", GL_RGBA, GL_UNSIGNED_BYTE);
    Utils::println("create genius texture={}", genius_texture.texture_id);
    int i = 0;
    for (auto it = heros.begin(); it != heros.end(); ++it, ++i) {
        HeroType type = it->first;
        std::shared_ptr<Button> hero_btn = std::make_shared<Button>(heros[type]->name());
        hero_button[type] = pick_win->buildChildElement(hero_btn);
        hero_btn->styleSheet().size = Eigen::Vector2f(0.16, 0.2);
        hero_btn->styleSheet().position = Eigen::Vector2f(0.2 + i * 0.225, 0.35);
        hero_btn->addEventHandler<MouseEvent>([heros, hero_btn, type, this](const MouseEvent &event) {
            // button click handle
            // hero_btn->styleSheet().scale = ScaleFactor(1, 1);
            if (event.buttons() == LeftButton && event.action() == MousePress) {
                fsm.step(PickHeroEvent{_name, type});
                Utils::println("btn {} click", heros.at(type)->name());
            } else if (event.action() == MouseMove) {
                // hero_btn->styleSheet().scale = ScaleFactor(1.1, 1.1);
            }
        });
        hero_btn->addImage(heros_img[type]);
        hero_btn->addTexture(texture, Eigen::Vector2f(-0.2, -0.2), Eigen::Vector2f(1.4, 1.4));
        Utils::println("genre path={}", genre_img_path[static_cast<SkillGenreType>(i)]);
        hero_btn->addImage(genre_img_path[static_cast<SkillGenreType>(i)], Eigen::Vector2f(0.05, 0.05),
                           Eigen::Vector2f(0.15, 0.2));
        hero_btn->addTexture(genius_texture, Eigen::Vector2f(0.7, 0.7), Eigen::Vector2f(0.2, 0.26));
        // hero_btn->addText(it->second->name(), Eigen::Vector2f(0.4, 0.8), Eigen::Vector2f(0.6, 0.2));
    }
    std::shared_ptr<Button> refresh_btn = std::make_shared<Button>("refresh");
    std::shared_ptr<Button> random_btn = std::make_shared<Button>("random");
    // percentage of parent window
    refresh_btn->styleSheet().position = Eigen::Vector2f(0.375, 0.6);
    refresh_btn->styleSheet().size = Eigen::Vector2f(0.05, 0.05);
    refresh_btn->styleSheet().rounded_param.radius = 5;

    // yellow
    // refresh_btn->addColor(Color(255, 255, 0, 255));
    // refresh_btn->addText("Refresh", Eigen::Vector2f(0.1, 0.25), Eigen::Vector2f(0.8, 0.8));
    random_btn->styleSheet().position = Eigen::Vector2f(0.525, 0.6);
    random_btn->styleSheet().size = Eigen::Vector2f(0.05, 0.05);
    random_btn->styleSheet().rounded_param.radius = 5;
    // green color
    // random_btn->addColor(Color(102, 255, 102, 255));
    // random_btn->addText("Random", Eigen::Vector2f(0.1, 0.25), Eigen::Vector2f(0.8, 0.8));
    pick_win->connect<ResizeEvent>(refresh_btn.get(),
                                   [](const ResizeEvent &event) { Utils::println("refresh resize"); });
    pick_win->connect<ResizeEvent>(random_btn.get(), [](const ResizeEvent &event) { Utils::println("random resize"); });
    pick_win->buildChildElement(refresh_btn);
    pick_win->buildChildElement(random_btn);
    _proxy = std::make_unique<ClientProxy>("localhost", 3490);
    if (!_proxy->login(_name)) {
        return;
    }
    _player = std::make_unique<Player>(_name);

    ImGuiWindowFlags window_flags =
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_MenuBar;

    pick_win->loadImage(assets_base_dir + "background.jpeg");
    // pick_win->styleSheet().position = Eigen::Vector2f(50, 50);
    // pick_win->styleSheet().size = Eigen::Vector2f(600, 400);
    pick_win->hideTabBar() = true;
    skillGenreInit(pick_win);

    game_window = pick_win;
    // define finite state machine
    fsm.transition(PickHeroState, PickHeroEvent{}, PrepareState,
                   [hero_button, refresh_btn, text_elem, random_btn, this](const PickHeroEvent &event) -> bool {
                       _proxy->pickHero(event.player_name, event.type);
                       _player->pickHero(event.type);
                       cur_cards = _proxy->fetchSkill(event.player_name);
                       for (auto it = hero_button.begin(); it != hero_button.end(); ++it) {
                           getElement<UIElement>(it->second)->close();
                       }
                       refresh_btn->close();
                       random_btn->close();
                       text_elem->close();
                       for (auto it = genre_handle.begin(); it != genre_handle.end(); ++it) {
                           getElement<Image>(it->second)->close();
                       }
                       return gameStart();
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

    // std::shared_ptr<Geometry::Arrow> arrow = std::make_shared<Geometry::Arrow>();
    // scene->addObject(std::make_shared<Geometry::Object>(arrow));
    // std::shared_ptr<Geometry::DoubleArrow> double_arrow = std::make_shared<Geometry::DoubleArrow>();
    // double_arrow->paintColor(Eigen::Vector3f(1,0,0));
    // scene->AddObject(double_arrow);
}

void Client::skillGenreInit(const std::shared_ptr<Window> &pick_win) {
    SkillGenreLibrary::instance().forEach([this](SkillGenreType type) { genre_enable[type] = true; });
    // FIXME: expose as parameter
    int disable_genre_num = 4;
    std::random_device dev;
    std::mt19937 rng(dev());
    std::uniform_int_distribution<std::mt19937::result_type> dist(0,
                                                                  static_cast<int>(SkillGenreType::END_OF_GENRE) - 1);
    // distribution in range [1, 6]
    std::unordered_set<int> used_type;
    for (int i = 0; i < disable_genre_num; ++i) {
        int idx = dist(rng);
        while (used_type.count(idx)) {
            idx = dist(rng);
        }
        genre_enable[static_cast<SkillGenreType>(idx)] = false;
        used_type.insert(idx);
    }
    int i = 0;
    for (auto it = genre_enable.begin(); it != genre_enable.end(); ++it, ++i) {
        SkillGenreType type = it->first;
        std::shared_ptr<Image> genre_img = std::make_shared<Image>(genre_img_path[type]);
        genre_handle[type] = pick_win->buildChildElement(genre_img);
        genre_img->styleSheet().size = Eigen::Vector2f(0.025, 0.05);
        genre_img->styleSheet().position = Eigen::Vector2f(0.25 + i * 0.04, 0.25);
    }
}

void Client::battleInit(const std::shared_ptr<Window> &pick_win) {
    std::shared_ptr<Button> shop_btn = std::make_shared<Button>("shop");
    UIElementHandle shop_handle = pick_win->buildChildElement(shop_btn);
    shop_btn->styleSheet().size = Eigen::Vector2f(0.08, 0.04);
    shop_btn->styleSheet().position = Eigen::Vector2f(0.45, 0.94);

    std::shared_ptr<Button> refresh_btn = std::make_shared<Button>("refresh");
    std::shared_ptr<Button> random_btn = std::make_shared<Button>("random");
    std::shared_ptr<Button> lock_btn = std::make_shared<Button>("lock");
    std::shared_ptr<Button> prepare_btn = std::make_shared<Button>("prepare");
    game_window->buildChildElement(refresh_btn);
    game_window->buildChildElement(random_btn);
    game_window->buildChildElement(lock_btn);
    game_window->buildChildElement(prepare_btn);
    // percentage of parent window
    refresh_btn->styleSheet().position = Eigen::Vector2f(0.72, 0.6);
    refresh_btn->styleSheet().size = Eigen::Vector2f(0.07, 0.065);
    refresh_btn->addImage(assets_base_dir + "refresh.png");
    refresh_btn->addText("20", Eigen::Vector2f(0.74, 0.34), Eigen::Vector2f(0.3, 0.6));

    random_btn->styleSheet().position = Eigen::Vector2f(0.72, 0.68);
    random_btn->styleSheet().size = Eigen::Vector2f(0.07, 0.065);
    random_btn->addImage(assets_base_dir + "random.png");
    random_btn->addText("100", Eigen::Vector2f(0.72, 0.34), Eigen::Vector2f(0.3, 0.6));

    lock_btn->styleSheet().position = Eigen::Vector2f(0.72, 0.76);
    lock_btn->styleSheet().size = Eigen::Vector2f(0.07, 0.065);
    lock_btn->addImage(assets_base_dir + "lock.png");
    lock_btn->addText("lock", Eigen::Vector2f(0.6, 0.32), Eigen::Vector2f(0.5, 0.6));

    prepare_btn->styleSheet().position = Eigen::Vector2f(0.72, 0.84);
    prepare_btn->styleSheet().size = Eigen::Vector2f(0.07, 0.065);
    prepare_btn->addImage(assets_base_dir + "prepare.png");
    prepare_btn->addText("prep", Eigen::Vector2f(0.6, 0.32), Eigen::Vector2f(0.5, 0.6));

    shop_btn->addEventHandler<MouseEvent>(
        [shop_btn, refresh_btn, random_btn, lock_btn, prepare_btn, this](const MouseEvent &event) {
            // button click handle
            // hero_btn->styleSheet().scale = ScaleFactor(1, 1);
            if (event.buttons() == LeftButton && event.action() == MousePress) {
                Utils::println("shop btn click");
                refresh_btn->styleSheet().visible = ~refresh_btn->styleSheet().visible;
                random_btn->styleSheet().visible = ~random_btn->styleSheet().visible;
                lock_btn->styleSheet().visible = ~lock_btn->styleSheet().visible;
                prepare_btn->styleSheet().visible = ~prepare_btn->styleSheet().visible;
            } else if (event.action() == MouseMove) {
                // hero_btn->styleSheet().scale = ScaleFactor(1.1, 1.1);
            }
        });
    shop_btn->addImage(assets_base_dir + "shop.png");
    int enable_idx = 0;
    int disable_idx = 0;
    for (auto it = genre_enable.begin(); it != genre_enable.end(); ++it) {
        SkillGenreType type = it->first;
        std::shared_ptr<Image> genre_img = std::make_shared<Image>(genre_img_path[type]);
        genre_handle[type] = pick_win->buildChildElement(genre_img);
        if (it->second) {
            genre_img->styleSheet().size = Eigen::Vector2f(0.016, 0.03);
            genre_img->styleSheet().position = Eigen::Vector2f(0.97, 0.086 + enable_idx * 0.04);
            ++enable_idx;
        } else {
            genre_img->styleSheet().size = Eigen::Vector2f(0.016, 0.03);
            genre_img->styleSheet().position = Eigen::Vector2f(0.9 + disable_idx * 0.02, 0.02);
            ++disable_idx;
        }
    }
    std::shared_ptr<Text> level_text = std::make_shared<Text>("Lv 1");
    game_window->buildChildElement(level_text);
    level_text->styleSheet().size = Eigen::Vector2f(0.016, 0.03);
    level_text->styleSheet().position = Eigen::Vector2f(0.96, 0.06);
    int card_num = cur_cards.size();
    Utils::println("card num={}", card_num);
    for (int i = 0; i < cur_cards.size(); ++i) {
        SkillType card_type = cur_cards[i];
        std::shared_ptr<Button> card = std::make_shared<Button>("card");
        card->addEventHandler<MouseEvent>([card_type, this](const MouseEvent &event) {
            if (event.buttons() == LeftButton && event.action() == MousePress) {
                _player->pickSill(card_type);
            } else if (event.action() == MouseMove) {
                // hero_btn->styleSheet().scale = ScaleFactor(1.1, 1.1);
            }
        });
        game_window->buildChildElement(card);
        card->styleSheet().size = Eigen::Vector2f(0.1, 0.24);
        card->styleSheet().position = Eigen::Vector2f(0.6 + (i - (card_num + 1) / 2) * 0.15, 0.6);
        card->addColor(Color(0, 0, 0, 255));
        card->addText("100", Eigen::Vector2f(0.4, 1.1), Eigen::Vector2f(0.5, 0.1));
    }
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
    header_hint = Utils::format("Round {} {} Prepare", round, timestamp);

    round += 1;
    _proxy->competitionBegin(_name);
}

bool Client::gameStart() {
    game_window->loadImage(assets_base_dir + "battle.jpg");
    battleInit(game_window);
    roundBegin();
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
