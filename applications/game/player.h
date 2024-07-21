#ifndef PLAYER_H
#define PLAYER_H

#include "hero.h"
#include "utils/tick.h"

enum GameState { PickHeroState, SyncState, ReadyState, PrepareState, FightState, PickItemState, EndGameState };

class Player : public Actor {
public:
    Player(const std::string &name) : Actor(name), card_slot(3), _gold(300) {}
    std::shared_ptr<Hero> hero() { return _hero; }
    std::atomic<bool> &prepare() { return parepared; }
    bool hasPrepare() const { return parepared; }
    int cardSlotNum() { return card_slot; }
    void roundEnd(bool is_fail, int hurt = 0);
    void pickHero(HeroType type);
    bool pickSill(SkillType skill_type);
    int getSkillLevel(SkillType skill_type);
    void tick(const Utils::Tick &t);

protected:
    int card_slot;
    int _gold;
    std::shared_ptr<Hero> _hero;
    std::shared_ptr<Pet> _pet;
    std::atomic<bool> parepared;
};

#endif