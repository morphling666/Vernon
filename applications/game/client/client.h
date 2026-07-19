#ifndef CLIENT_H
#define CLIENT_H

#include "arch/ui_system/application.h"
#include "client_proxy.h"
#include "env.h"
#include "scene/scene.h"
#include "skill_genre.h"

struct PickHeroEvent {
    std::string player_name;
    HeroType type;
};

struct PickSkillEvent {
    SkillType type;
};

struct PrepareTimeout {};

struct PrepareEndEvent {
    bool time_out;
};

struct FightEndEvent {
    bool time_out;
};

struct GameEndEvent {
    GameEndEvent(bool end) { game_end = end; }
    bool game_end;
};
struct BattleResult {
    bool end() const { return true; }
    int fire_gain = 0;
    bool is_hit = false;
    bool is_avoid = false;
    int hp_loss = 0;
    int hp_gain = 0;
    int player_hp = 0;
    int other_hp = 0;
    int winnder = -1;
};

struct TickUpdate {
    std::chrono::duration<double> elapsed;
    std::chrono::duration<double> step;
    BattleResult *result;
};

struct BattleLogicFrame {
    std::chrono::duration<double> start_time;
    BattleResult results;
};

struct RoundInfo {
    std::shared_ptr<Hero> enermy;
    int winner = -1;
};

enum BattleState { InBattle, BattleEnd };

struct BattleEvent {

    bool mana_full;
};

namespace vernon {

inline std::string assets_base_dir = vernon_base_dir + "applications/game/assets/";

class Client : public Application {
public:
    friend class PrepareUI;
    Client(const std::string &name);
    std::string &name() { return _name; }
    const std::string &name() const { return _name; }
    void sceneSetup();
    void skillGenreInit();
    void battleInit();
    void battle();
    void clearResource();
    ~Client();

private:
    void battleFsmInit();
    void updateHierarchy();
    void battleRender();
    BattleLogicFrame logicFrameLerp(float t, BattleLogicFrame &prev, BattleLogicFrame &next);
    GameState gameStart();
    bool gameEnd();
    void roundBegin();
    std::unique_ptr<Scene> scene;
    SkillGenreLibrary genre_lib;

    std::unique_ptr<Player> _player;
    std::string _name;
    std::shared_ptr<Window> game_window;
    FiniteStateMachine<GameState> fsm;
    std::function<void()> default_render;

    int hero_num;
    float _time_step = 20.0f;
    float timestamp = 0;
    bool in_game = false;
    int round = 0;
    int cur_frame;
    FiniteStateMachine<BattleState> battle_fsm;
    std::queue<std::function<void()>> event_queue;
    utils::Tick prepare_tick;
    // bool prepare_start = false;
    EventHandler battle_manager;

    std::vector<SkillType> cur_cards;
    std::unordered_map<SkillType, std::shared_ptr<Button>> skill_cards;
    utils::LogicTick logic_battle_tick;
    utils::Tick battle_tick;
    bool battle_end;
    float logic_frame_step;
    std::unordered_map<int, std::shared_ptr<Hero>> enermys;
    std::unordered_map<int, std::vector<BattleLogicFrame>> battle_logic_frame;
    std::vector<RoundInfo> round_info;
    std::vector<bool> battle_result;
    std::string header_hint;
    std::unordered_map<SkillGenreType, std::string> genre_img_path;
    // enable genre
    std::unordered_map<SkillGenreType, bool> genre_enable;
    std::unordered_map<SkillGenreType, UIElementHandle> genre_handle;
};

} // namespace vernon
#endif