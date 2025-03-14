#ifndef SERVER_H
#define SERVER_H

#include "arch/ui_system/application.h"
#include "server_proxy.h"

using namespace vernon;

class Server : public Application {
public:
    Server();
    void registerAccount(const std::string &name);
    // void connectClient(Client *client);
    Player *login(const std::string &name);
    void pickHero(const std::string &name, HeroType type);
    void pickSkill(const std::string &name, SkillType type);
    void refreshSkill(const std::string &name);
    void fetchSkill(const std::string &name);
    void clearResource();
    ~Server();

private:
    bool gameStart();
    bool gameEnd();
    void roundBegin();
    std::mutex skill_mutex;
    int max_player_num;
    std::atomic<int> picked_player_num;
    FiniteStateMachine<GameState> fsm;
    // std::function<void()> default_render;
    // std::unordered_map<std::string, Client *> client_map;
    std::unordered_map<std::string, std::unique_ptr<Player>> player_map;
    std::vector<std::pair<Player *, Player *>> competitors;
    std::vector<std::thread> competitions;
    float _time_step = 20.0f;
    float timestamp = 0;
    bool in_game = false;
    int round = 0;
    Eigen::Vector2f prev_cursor_pos;
    Eigen::Vector2f cur_cursor_pos;
};

#endif