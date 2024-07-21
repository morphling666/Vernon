#include "server.h"
#include "arch/ui_system/dialog.h"
#include "imgui.h"
#include <mutex>

#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

Server::Server() : max_player_num(2), picked_player_num(0), fsm(PickHeroState) {
    registerAccount("player0");
    registerAccount("player1");
    SkillCardPool::instance().initializePool();
    // HeroLibrary::instance();
}

void Server::registerAccount(const std::string &name) {
    if (!player_map.count(name)) {
        player_map[name].reset(new Player(name));
    }
}

void Server::connectClient(Client *client) { client_map[client->name()] = client; }

Player *Server::login(const std::string &name) {
    if (player_map.count(name)) {
        return player_map[name].get();
    }
    return nullptr;
}

void Server::pickHero(const std::string &name, HeroType type) {
    if (player_map.count(name)) {
        player_map[name]->pickHero(type);
        picked_player_num.fetch_add(1);
    }
}

void Server::refreshSkill(const std::string &name) {
    if (player_map.count(name)) {
        std::unique_lock<std::mutex> lock(skill_mutex);
        std::vector<std::shared_ptr<Skill>> skills =
            SkillCardPool::instance().fetchSkill(player_map[name]->cardSlotNum());
    }
}

void Server::fetchSkill(const std::string &name) {
    while (picked_player_num != max_player_num)
        ;
    if (player_map.count(name)) {
        std::vector<std::shared_ptr<Skill>> skills =
            SkillCardPool::instance().fetchSkill(player_map[name]->cardSlotNum());
    }
}

void Server::pickSkill(const std::string &name, SkillType type) {
    if (player_map.count(name)) {
        player_map[name]->pickSill(skill);
    }
}

void Server::roundBegin() {
    round += 1;
    int competition_num = (player_map.size() + 1) / 2;
    std::atomic<int> ready_num(0);
    competitions.resize(competition_num);
    std::vector<Tick> t(competition_num);
    for (int i = 0; i < competition_num; ++i) {
        competitions[i] = std::thread([i, competition_num, &ready_num, &t, this]() {
            competitors[i].first->setCompetitor(competitors[i].second);
            ready_num.fetch_add(1);
            while (ready_num != competition_num)
                ;
            while (!t[i].end()) {
                competitors[i].first->tick(t[i]);
                t[i].step();
            }
        });
    }
    for (int i = 0; i < competition_num; ++i) {
        competitions[i].join();
    }
    t.end();
}

bool Server::gameStart() {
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

bool Server::gameEnd() {
    timestamp = 0;
    in_game = false;
    // window->render_pass = default_render;
    return true;
}

void Server::clearResource() {}

Server::~Server() { clearResource(); }
