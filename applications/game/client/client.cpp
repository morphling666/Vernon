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

Client::Client(const std::string &name)
    : Application(name, 1280, 720), fsm(PickHeroState), _name(name), hero_num(3), prepare_tick(50s),
      logic_battle_tick(50s), battle_tick(50s) {
    UIElementHandle dock_space = buildDockSpace();
    // GLint maxTextureUnits, maxTextureIDs;
    // glGetIntegerv(GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS, &maxTextureUnits);
    // glGetIntegerv(GL_MAX_TEXTURE_IMAGE_UNITS, &maxTextureIDs);

    // std::cout << "Maximum number of texture units: " << maxTextureUnits << std::endl;
    // std::cout << "Maximum number of texture IDs: " << maxTextureIDs << std::endl;
    // hero pick window
    game_window = std::make_shared<Window>("Hero Pick");
    UIElementHandle hero_pick_window = buildWindow(game_window, dock_space);
    mouse_cursor.loadImage(assets_base_dir + "cursor/cursor.png");
    VisualEffect &win_visual = game_window->styleSheet().visual;
    // backgroud image
    win_visual.addImage(Uri{assets_base_dir + "background.jpeg"});
    // header display round and round time remaining
    win_visual.addImage(Uri{assets_base_dir + "header.png"},
                        Rectangle(Eigen::Vector2f(0.4, 0.0), Eigen::Vector2f(0.6, 0.08)));
    header_hint = Utils::format("Round {} {} Pick Hero", round, timestamp);
    win_visual.addVisualCallback([this](const Painter &painter) {
        Rectangle header_rect(Eigen::Vector2f(0.45, 0.02), Eigen::Vector2f(0.55, 0.06));
        painter.fillRectText(header_rect, header_hint);
        Rectangle info_rect(Eigen::Vector2f(0.42, 0.2), Eigen::Vector2f(0.6, 0.26));
        painter.fillRectText(info_rect, "Skill Genres appear in this game");
    });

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
    Utils::println("create genius texture={}", genius_texture.textureId());
    int i = 0;
    for (auto it = heros.begin(); it != heros.end(); ++it, ++i) {
        HeroType type = it->first;
        std::shared_ptr<Button> hero_btn = std::make_shared<Button>(heros[type]->name());
        hero_button[type] = game_window->buildChildElement(hero_btn);
        StyleSheet &btn_sheet = hero_btn->styleSheet();
        btn_sheet.size = Eigen::Vector2f(0.16, 0.2);
        btn_sheet.position = Eigen::Vector2f(0.2 + i * 0.225, 0.35);
        hero_btn->addEventHandler<MouseEvent>([hero_btn, type, this](const MouseEvent &event) {
            // button click handle
            // hero_btn->styleSheet().scale = ScaleFactor(1, 1);
            if (event.buttons() == LeftButton && event.action() == MousePress) {
                fsm.step(PickHeroEvent{_name, type});
                // hero_btn->styleSheet().visible = false;
                // Utils::println("btn {} click", heros.at(type)->name());
            } else if (event.action() == MouseMove) {
                // hero_btn->styleSheet().scale = ScaleFactor(1.1, 1.1);
            }
        });
        btn_sheet.visual.addImage(Uri{heros_img[type]});
        btn_sheet.visual.addImage(texture, Rectangle(Eigen::Vector2f(-0.2, -0.2), Eigen::Vector2f(1.2, 1.2)));
        btn_sheet.visual.addImage(Uri{genre_img_path[static_cast<SkillGenreType>(i)]},
                                  Rectangle(Eigen::Vector2f(0.05, 0.05), Eigen::Vector2f(0.2, 0.25)));
        btn_sheet.visual.addImage(genius_texture, Rectangle(Eigen::Vector2f(0.7, 0.7), Eigen::Vector2f(0.9, 0.96)));
        // hero_btn->addText(it->second->name(), Eigen::Vector2f(0.4, 0.8), Eigen::Vector2f(0.6, 0.2));
    }
    std::shared_ptr<Button> refresh_btn = std::make_shared<Button>("refresh");
    std::shared_ptr<Button> random_btn = std::make_shared<Button>("random");
    // percentage of parent window
    refresh_btn->styleSheet().position = Eigen::Vector2f(0.375, 0.6);
    refresh_btn->styleSheet().size = Eigen::Vector2f(0.05, 0.05);
    refresh_btn->styleSheet().rounding = 5;

    // yellow
    // refresh_btn->addColor(Color(255, 255, 0, 255));
    // refresh_btn->addText("Refresh", Eigen::Vector2f(0.1, 0.25), Eigen::Vector2f(0.8, 0.8));
    random_btn->styleSheet().position = Eigen::Vector2f(0.525, 0.6);
    random_btn->styleSheet().size = Eigen::Vector2f(0.05, 0.05);
    random_btn->styleSheet().rounding = 5;
    // green color
    // random_btn->addColor(Color(102, 255, 102, 255));
    // random_btn->addText("Random", Eigen::Vector2f(0.1, 0.25), Eigen::Vector2f(0.8, 0.8));
    // pick_win->connect<ResizeEvent>(refresh_btn.get(),
    //                                [](const ResizeEvent &event) { Utils::println("refresh resize"); });
    // pick_win->connect<ResizeEvent>(random_btn.get(), [](const ResizeEvent &event) { Utils::println("random resize");
    // });
    game_window->buildChildElement(refresh_btn);
    game_window->buildChildElement(random_btn);
    // _proxy = std::make_unique<ClientProxy>("localhost", 3490);
    // if (!_proxy->login(_name)) {
    //     return;
    // }
    _player = std::make_unique<Player>(_name);
    ImGuiWindowFlags window_flags =
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_MenuBar;
    game_window->hideTabBar() = true;
    skillGenreInit();
    // sceneSetup();
    // define finite state machine
    fsm.transition<PickHeroEvent>(
           PickHeroState, []() {},
           [this](const PickHeroEvent &event) {
               _player->pickHero(event.type);
               cur_cards = SkillCardPool::instance().fetchSkill(_player.get());
               game_window->closeChildren();
               return gameStart();
           },
           [this]() {
               prepare_tick.start(
                   [this]() {
                       if (_player->hasPrepare()) {
                           return true;
                       }
                       return false;
                   },
                   [this]() {
                       Utils::println("tick end");
                       fsm.step(PrepareEndEvent{});
                   });
           })
        .transition<PrepareEndEvent>(
            PrepareState, [] {},
            [this](const PrepareEndEvent &event) {
                enermys[round] = HeroLibrary::instance().createHero(PUDGE);
                Utils::println("round:{}", round);
                return FightState;
            },
            [this]() { battle(); })
        .transition<FightEndEvent>(FightState, [this](const FightEndEvent &event) {
            _player->prepare() = false;
            if (round == 1) {
                return EndGameState;
            }
            return PrepareState;
        });
}

void Client::sceneSetup() {
    // init scene
    scene = std::make_unique<Scene>();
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
    Render::RenderPassHandle cubemap_pass =
        scene->render_graph.buildPass<Vernon::Render::CubeMapEnvironmentPass>("cubemap_pass", faces);
    Render::RenderPassHandle forward_pass =
        scene->render_graph.buildPass<Vernon::Render::ForwardRenderPass>("forward_pass");
    // scene->render_graph.addDependency(shadow_pass, cubemap_pass);
    scene->render_graph.addDependency(cubemap_pass, forward_pass);
    scene->render_graph.finalize();

    // std::shared_ptr<Geometry::Arrow> arrow = std::make_shared<Geometry::Arrow>();
    // scene->addObject(std::make_shared<Geometry::Object>(arrow));
    // std::shared_ptr<Geometry::DoubleArrow> double_arrow = std::make_shared<Geometry::DoubleArrow>();
    // double_arrow->paintColor(Eigen::Vector3f(1,0,0));
    // scene->AddObject(double_arrow);
    addPresentSystem([this]() { scene->render(); });
}

void Client::skillGenreInit() {
    genre_lib.forEach([this](SkillGenreType type) { genre_enable[type] = true; });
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
    VisualEffect &win_visual = game_window->styleSheet().visual;
    int i = 0;
    for (auto it = genre_enable.begin(); it != genre_enable.end(); ++it, ++i) {
        SkillGenreType type = it->first;
        win_visual.addImage(Uri{genre_img_path[type]},
                            Rectangle(Eigen::Vector2f(0.25 + i * 0.04, 0.25), Eigen::Vector2f(0.275 + i * 0.04, 0.3)));
    }
}

void Client::battleInit() {
    std::shared_ptr<Button> shop_btn = std::make_shared<Button>("shop");
    UIElementHandle shop_handle = game_window->buildChildElement(shop_btn);
    StyleSheet &shop_sheet = shop_btn->styleSheet();
    shop_sheet.size = Eigen::Vector2f(0.08, 0.04);
    shop_sheet.position = Eigen::Vector2f(0.45, 0.94);

    std::shared_ptr<Button> refresh_btn = std::make_shared<Button>("refresh");
    std::shared_ptr<Button> random_btn = std::make_shared<Button>("random");
    std::shared_ptr<Button> lock_btn = std::make_shared<Button>("lock");
    std::shared_ptr<Button> prepare_btn = std::make_shared<Button>("prepare");
    game_window->buildChildElement(refresh_btn);
    game_window->buildChildElement(random_btn);
    game_window->buildChildElement(lock_btn);
    game_window->buildChildElement(prepare_btn);
    // percentage of parent window
    StyleSheet &refresh_sheet = refresh_btn->styleSheet();
    refresh_sheet.position = Eigen::Vector2f(0.72, 0.6);
    refresh_sheet.size = Eigen::Vector2f(0.07, 0.065);
    refresh_sheet.visual.addImage(Uri{assets_base_dir + "refresh.png"});
    refresh_sheet.visual.addText(PlainText{"20"}, Rectangle(Eigen::Vector2f(0.74, 0.34), Eigen::Vector2f(0.3, 0.6)));

    StyleSheet &random_sheet = random_btn->styleSheet();
    random_sheet.position = Eigen::Vector2f(0.72, 0.68);
    random_sheet.size = Eigen::Vector2f(0.07, 0.065);
    random_sheet.visual.addImage(Uri{assets_base_dir + "random.png"});
    random_sheet.visual.addText(PlainText{"100"}, Rectangle(Eigen::Vector2f(0.72, 0.34), Eigen::Vector2f(0.3, 0.6)));

    StyleSheet &lock_sheet = lock_btn->styleSheet();
    lock_sheet.position = Eigen::Vector2f(0.72, 0.76);
    lock_sheet.size = Eigen::Vector2f(0.07, 0.065);
    lock_sheet.visual.addImage(Uri{assets_base_dir + "lock.png"});
    lock_sheet.visual.addText(PlainText{"lock"}, Rectangle(Eigen::Vector2f(0.6, 0.32), Eigen::Vector2f(0.5, 0.6)));

    StyleSheet &prepare_sheet = prepare_btn->styleSheet();
    prepare_sheet.position = Eigen::Vector2f(0.72, 0.84);
    prepare_sheet.size = Eigen::Vector2f(0.07, 0.065);
    prepare_sheet.visual.addImage(Uri{assets_base_dir + "prepare.png"});
    prepare_sheet.visual.addText(PlainText{"prep"}, Rectangle(Eigen::Vector2f(0.6, 0.32), Eigen::Vector2f(0.5, 0.6)));
    prepare_btn->addEventHandler<MouseEvent>([this](const MouseEvent &event) {
        if (event.buttons() == LeftButton && event.action() == MousePress) {
            _player->prepare() = true;
            Utils::println("prepared");
            // TODO: change prepare btn image
            // prepare_btn->setImage(0, assets_base_dir + "prepare.png");
        }
    });

    shop_btn->addEventHandler<MouseEvent>(
        [shop_btn, refresh_btn, random_btn, lock_btn, prepare_btn, this](const MouseEvent &event) {
            // button click handle
            // hero_btn->styleSheet().scale = ScaleFactor(1, 1);
            if (event.buttons() == LeftButton && event.action() == MousePress) {
                Utils::println("shop btn click");
                refresh_btn->styleSheet().visible = !refresh_btn->styleSheet().visible;
                random_btn->styleSheet().visible = !random_btn->styleSheet().visible;
                lock_btn->styleSheet().visible = !lock_btn->styleSheet().visible;
                prepare_btn->styleSheet().visible = !prepare_btn->styleSheet().visible;
                for (auto &card : skill_cards) {
                    card.second->styleSheet().visible = !card.second->styleSheet().visible;
                }
            } else if (event.action() == MouseMove) {
                // hero_btn->styleSheet().scale = ScaleFactor(1.1, 1.1);
            }
        });
    shop_sheet.visual.addImage(Uri{assets_base_dir + "shop.png"});
    int enable_idx = 0;
    int disable_idx = 0;
    for (auto it = genre_enable.begin(); it != genre_enable.end(); ++it) {
        SkillGenreType type = it->first;
        Rectangle rect;
        if (it->second) {
            Eigen::Vector2f min_v = Eigen::Vector2f(0.97, 0.086 + enable_idx * 0.04);
            Eigen::Vector2f max_v = min_v + Eigen::Vector2f(0.016, 0.03);
            rect.aabb.buildBox(min_v, max_v);
            ++enable_idx;
        } else {
            Eigen::Vector2f min_v = Eigen::Vector2f(0.9 + disable_idx * 0.02, 0.02);
            Eigen::Vector2f max_v = min_v + Eigen::Vector2f(0.016, 0.03);
            rect.aabb.buildBox(min_v, max_v);
            ++disable_idx;
        }
        game_window->styleSheet().visual.addImage(Uri{genre_img_path[type]}, rect);
    }
    game_window->styleSheet().visual.addText(PlainText{"Lv 1"},
                                             Rectangle(Eigen::Vector2f(0.96, 0.06), Eigen::Vector2f(0.986, 0.09)));
    int card_num = cur_cards.size();
    Utils::println("card num={}", card_num);
    for (int i = 0; i < cur_cards.size(); ++i) {
        SkillType card_type = cur_cards[i];
        std::shared_ptr<Button> card = std::make_shared<Button>("card");
        skill_cards[card_type] = card;
        card->addEventHandler<MouseEvent>([card_type, this](const MouseEvent &event) {
            if (event.buttons() == LeftButton && event.action() == MousePress) {
                _player->pickSill(card_type);
            } else if (event.action() == MouseMove) {
                // hero_btn->styleSheet().scale = ScaleFactor(1.1, 1.1);
            }
        });
        game_window->buildChildElement(card);
        StyleSheet &card_sheet = card->styleSheet();
        card_sheet.size = Eigen::Vector2f(0.1, 0.24);
        card_sheet.position = Eigen::Vector2f(0.6 + (i - (card_num + 1) / 2) * 0.15, 0.6);
        card_sheet.visual.addColor(Color4(100, 100, 100, 255));
        card_sheet.visual.addText(PlainText{"100"}, Rectangle(Eigen::Vector2f(0.4, 1.1), Eigen::Vector2f(0.5, 0.1)));
    }
}

// void Client::emitBattleEvent(const BattleResult &result) {
//     if (result.fire_gain > 0) {
//         int gain = result.fire_gain;
//         event_queue.push([this, gain]() {
//             battle_fsm.step(FireGainEvent(gain));
//         });
//     }
//     if (result.is_avoid) {
//         event_queue.push([this]() {
//             battle_fsm.step(AvoidDamageEvent());
//         });
//     }
// }

// void Client::battleFsmInit() {
//     battle_fsm.transition<AttackHitEvent>(InBattle, [this](const AttackHitEvent &event) {
//         auto hero = _player->hero();
//         if (event.result.hp_loss >= hero.cur_hp) {
//             return BattleEnd;
//         }
//         for (auto &skill: hero->skills()) {
//             skill.second->handleEvent(event);
//             emitBattleEvent(event.result);
//         }
//         for (auto &skill: enermy->skills()) {
//             skill.second->handleEvent(event);
//             emitBattleEvent(event.result);
//         }
//         return InBattle;
//     }).transition<TimeOutEvent>(InBattle, [](const TimeOutEvent &event) {
//         return BattleEnd;
//     });
// }

bool attackHappen(float ts, float speed) { return ((ts / speed) - std::floor(ts / speed)) > 1e-4; }

BattleResult calcResults(const std::chrono::duration<double> &ts, const std::shared_ptr<Hero> &role1,
                         const std::shared_ptr<Hero> &role2) {
    BattleResult result;
    result.player_hp = (1.0 - (ts / 30s)) * role1->property().health_point;
    result.other_hp = (1.0 - (ts / 20s)) * role2->property().health_point;
    Utils::println("player hp={}, other hp={}", result.player_hp, result.other_hp);
    if (result.player_hp <= 0) {
        result.winnder = 0;
    } else if (result.other_hp <= 0) {
        result.winnder = 1;
    }
    return result;
}

void Client::battle() {
    int i = 0;
    std::chrono::milliseconds step(10ms);
    // logic_battle_tick.start(step, [i, step, this]() {
    //     BattleResult results;
    //     std::chrono::milliseconds start_time(step * i);
    //     results = calcResults(start_time, _player->hero(), enermys[round]);
    //     battle_logic_frame[round].emplace_back(BattleLogicFrame{start_time, results});
    //     if (results.winnder != -1) {
    //         return true;
    //     }
    //     return false;
    // },[this]() {
    // });
    // BattleResult result;
    // Utils::LogicTick tick(50s);
    // int iter = 0;
    // std::queue<std::function<void()>> event_buffer;
    // event_queue.push([&tick, &event_buffer, step, this]() {
    //     auto elapsed = tick.elapsed();
    //     auto prev_elapse = elapsed - step;
    //     auto hero = _player->hero();
    //     int attck_speed = hero->property()._attack_freq;
    //     event_buffer.push([this]() {
    //         // attack handler
    //         for (auto &skill: hero->skills()) {
    //             skill->handle<TickUpdate>(TickUpdate{tick.elapsed()});
    //         }
    //     });
    //     if ((elapsed - prev_elapse).count() / attck_speed >= 1) {
    //         if (attack_hit()) {
    //             event_buffer.push([this]() {
    //                 // attack handler
    //                 for (auto &skill: hero->skills()) {
    //                     skill->handle<AttackHitEvent>(AttackHitEvent{&event_buffer});
    //                 }
    //             });
    //         }
    //     }
    //     auto enermy = enermys[round];
    //     event_buffer.push([this]() {
    //         // attack handler
    //         for (auto &skill: enermy->skills()) {
    //             skill->handle<TickUpdate>(TickUpdate{tick.elapsed()});
    //         }
    //     });
    //     if ((elapsed - prev_elapse).count() / enermy->property().attck_speed >= 1) {
    //         if (attack_hit()) {
    //             event_buffer.push([this]() {
    //                 // attack handler
    //                 for (auto &skill: hero->skills()) {
    //                     skill->handle<AttackHitEvent>(AttackHitEvent{&event_buffer});
    //                 }
    //             });
    //         }
    //     }
    //     tick.step();
    // });
    // while (!event_queue.empty() && iter < 100) {
    //     while (!event_queue.empty()) {
    //         event_queue.front()();
    //         event_queue.pop();
    //     }
    //     event_queue.swap(event_buffer);
    //     tick.step(10ms);
    // }
    // clearup queue
    // event_queue = std::queue<std::function<void()>>();
    std::chrono::duration<double> start_time(0ms);
    while (start_time < 50s) {
        BattleResult results;
        results = calcResults(start_time, _player->hero(), enermys[round]);
        battle_logic_frame[round].emplace_back(BattleLogicFrame{start_time, results});
        if (results.winnder != -1) {
            break;
        }
        start_time += step;
    }
    // each render frame update color
    game_window->styleSheet().visual.addVisualCallback([step, this](const Painter &painter) {
        std::chrono::duration<double> elapse = battle_tick.elapsed();
        int index = elapse / step;
        if (index >= battle_logic_frame[round].size()) {
            index = battle_logic_frame[round].size() - 1;
        }
        BattleLogicFrame &frame = battle_logic_frame[round][index];
        if (!battle_tick.finish()) {
            if (frame.results.winnder != -1) {
                battle_tick.stop();
            }
        }
        // draw player healthbar
        float ratio1 = (float)frame.results.player_hp / 1000;
        painter.fillRectColor(Rectangle(Eigen::Vector2f(0.4, 0.48), Eigen::Vector2f(0.6, 0.52)),
                              Color4(255, 0, 0, 255));
        painter.fillRectColor(Rectangle(Eigen::Vector2f(0.42, 0.49), Eigen::Vector2f(0.42 + ratio1 * 0.07, 0.51)),
                              Color4(0, 255, 0, 255));
        // painter.fillRectImage(health_bar, Rectangle(Eigen::Vector2f(0.2, 0.5), Eigen::Vector2f(0.3, 0.05)));
        // draw enermy healthbar
        float ratio2 = (float)frame.results.other_hp / 1000;
        painter.fillRectColor(Rectangle(Eigen::Vector2f(0.51, 0.49), Eigen::Vector2f(0.51 + ratio2 * 0.07, 0.51)),
                              Color4(0, 255, 0, 255));
        // painter.fillRectImage(health_bar, Rectangle(Eigen::Vector2f(0.2, 0.5), Eigen::Vector2f(0.3, 0.05)));
    });
    Utils::println("tick start");
    battle_tick.start([]() { return false; },
                      [this]() {
                          Utils::println("tick end");
                          fsm.step(FightEndEvent{});
                      });
}

void Client::updateHierarchy() {}

void Client::battleRender() {
    // std::vector<BattleLogicFrame> &frame = battle_logic_frame[round];
    // BattleLogicFrame logic_frame = logicFrameLerp(tick.timestamp, frame[cur_frame], frame[cur_frame + 1]);
    // if (tick.timestamp + logic_frame_step >= cur_frame * logic_frame_step) {
    //     cur_frame += 1;
    // }
    // drawLogicFrame(logic_frame);
}

BattleLogicFrame Client::logicFrameLerp(float t, BattleLogicFrame &prev, BattleLogicFrame &next) {
    BattleLogicFrame frame;
    // float scale = (t - cur_frame * logic_frame_step) / logic_frame_step;
    // frame.enermy_health = scale * (next.enermy_health - prev.enermy_health) + prev.enermy_health;
    // frame.hero_health = scale * (next.hero_health - prev.hero_health) + prev.hero_health;
    return frame;
}

void Client::roundBegin() {
    game_window->styleSheet().visual.addImage(Uri{assets_base_dir + "header.png"},
                                              Rectangle(Eigen::Vector2f(0.4, 0.0), Eigen::Vector2f(0.6, 0.08)));
    game_window->styleSheet().visual.addVisualCallback([this](const Painter &painter) {
        // std::cout<<"elapse:"<<prepare_tick.elapsed().count() << std::endl;
        if (fsm.currentState() == PrepareState) {
            int remain = 50 - prepare_tick.elapsed().count();
            if (remain < 0)
                remain = 0;
            header_hint = Utils::format("Round {} {} Prepare", round, remain);
        } else if (fsm.currentState() == FightState) {
            int remain = 50 - battle_tick.elapsed().count();
            if (remain < 0)
                remain = 0;
            header_hint = Utils::format("Round {} {} Fight", round, remain);
        }
        Rectangle header_rect(Eigen::Vector2f(0.45, 0.02), Eigen::Vector2f(0.55, 0.06));
        painter.fillRectText(header_rect, header_hint);
    });
    round += 1;
}

GameState Client::gameStart() {
    game_window->styleSheet().visual.addImage(Uri{assets_base_dir + "battle.jpg"});
    // game_window->addEventHandler<ResizeEvent>([this](const ResizeEvent &event) {
    //     float width = event.new_size.x();
    //     float height = event.new_size.y();
    //     default_camera->setPerspective(45, width, height, 0.1f, 1000.0f);
    //     scene->resize(event.new_size.x(), event.new_size.y());
    // });
    // game_window->styleSheet().visual.addVisualCallback([this](const Painter &painter) {
    //     painter.fillRectImage(Rectangle(), scene->framebuffer().textureId());
    // });
    battleInit();
    roundBegin();
    return PrepareState;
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
