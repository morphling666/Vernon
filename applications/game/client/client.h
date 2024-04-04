#ifndef CLIENT_H
#define CLIENT_H

#include "arch/ui_system/application.h"
#include "client_proxy.h"
#include "scene.h"
#include "skill_genre.h"

struct PickHeroEvent : public Vernon::Event {
    PickHeroEvent() { encoding = 0; }
    PickHeroEvent(const std::string &pname, HeroType t) : PickHeroEvent() {
        player_name = pname;
        type = t;
    }
    std::string player_name;
    HeroType type;
};

struct PickSkillEvent : public Vernon::Event {
    PickSkillEvent() { encoding = 1; }
    PickSkillEvent(SkillType t) : PickSkillEvent() { type = t; }
    SkillType type;
};

struct PrepareEndEvent : public Vernon::Event {
    PrepareEndEvent() { encoding = 2; }
    PrepareEndEvent(bool end) : PrepareEndEvent() { time_out = end; }
    bool time_out;
};

struct FightEndEvent : public Vernon::Event {
    FightEndEvent() { encoding = 3; }
    FightEndEvent(bool end) : FightEndEvent() { time_out = end; }
    bool time_out;
};

struct GameEndEvent : public Vernon::Event {
    GameEndEvent() { encoding = 4; }
    GameEndEvent(bool end) : GameEndEvent() { game_end = end; }
    bool game_end;
};

struct LogicFrame {
    int health_loss;
    int time_step;
};

namespace Vernon {

class Client : public Application {
public:
    Client(const std::string &name);
    std::string &name() { return _name; }
    const std::string &name() const { return _name; }
    void sceneSetup();
    void skillGenreInit(const std::shared_ptr<Window> &pick_win);
    void battleInit(const std::shared_ptr<Window> &pick_win);
    void clearResource();
    ~Client();

private:
    void updateHierarchy();
    bool cameraPositionMove(Direction dir);
    bool cameraFocusMove(const Eigen::Vector2f &screen_pos);
    bool cameraViewScale(const Eigen::Vector2f &delta);
    bool gameStart();
    bool gameEnd();
    void roundBegin();
    std::unique_ptr<Scene> scene;
    std::unique_ptr<ClientProxy> _proxy;
    std::unique_ptr<Player> _player;
    std::string _name;
    OpenGLWindow *window;
    std::shared_ptr<Window> game_window;
    FiniteStateMachine<GameState> fsm;
    std::function<void()> default_render;
    std::vector<LogicFrame> logic_frame;
    int hero_num;
    float _time_step = 20.0f;
    float timestamp = 0;
    bool in_game = false;
    int round = 0;
    std::vector<SkillType> cur_cards;
    Eigen::Vector2f prev_cursor_pos;
    Eigen::Vector2f cur_cursor_pos;
    std::string assets_base_dir;
    std::string header_hint;
    std::unordered_map<SkillGenreType, std::string> genre_img_path;
    // enable genre
    std::unordered_map<SkillGenreType, bool> genre_enable;
    std::unordered_map<SkillGenreType, UIElementHandle> genre_handle;
};

} // namespace Vernon
#endif