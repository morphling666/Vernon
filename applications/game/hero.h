#ifndef HERO_H
#define HERO_H
#include "scene/object.h"
#include <any>
#include <string>
#include <typeindex>

using namespace Vernon;

class EventHandler {
public:
    template <typename EventType> void addEventHandler(std::function<void(const EventType &)> handler) {
        target_handler[std::type_index(typeid(EventType))][this] = [handler](const std::any &event) {
            handler(std::any_cast<const EventType &>(event));
        };
    }
    template <typename EventType> void handleEvent(const EventType &event) {
        auto tid = std::type_index(typeid(EventType));
        if (target_handler.count(tid)) {
            for (auto &handle : target_handler[tid]) {
                handle.second(event);
            }
        }
    }
    template <typename EventType>
    void connect(EventHandler *src, EventHandler *target, std::function<void(const EventType &)> handler) {
        src->addEventHandler(handler, target);
    }
    template <typename EventType>
    void addEventHandler(std::function<void(const EventType &)> handler, EventHandler *target) {
        target_handler[std::type_index(typeid(EventType))][target] = [handler](const std::any &event) {
            handler(std::any_cast<const EventType &>(event));
        };
    }

protected:
    std::unordered_map<std::type_index, std::unordered_map<EventHandler *, std::function<void(const std::any &)>>>
        target_handler;
};

class Actor : public Geometry::Object, public EventHandler {
public:
    Actor(const std::string &name) : Object(name) {}
    virtual void tick() {}
};

enum SkillCategory { PHYSCAL_ATTACK = 0, SPELL_ATTACK = 1, AVOID_ATTACK = 2, DEFENSE = 3, FREEZE = 4, FANATICISM = 8 };

enum CardQuality { NORMAL = 1, MIDDLE = 2, HIGH = 4 };

enum SkillType { ATTACK_ENHANCE, AVOID_ENHANCE, ATTACK_FIRE, END_OF_SKILL };

class Skill : public EventHandler {
public:
    Skill(SkillCategory category, CardQuality quality, SkillType type)
        : _category(category), _quality(quality), _type(type), _level(1) {
        encoding = _type << 16 | 0;
    }
    const SkillType &type() const { return _type; }
    const int &level() const { return _level; }
    virtual void levelUpgrade() { _level += _quality; }

protected:
    SkillCategory _category;
    CardQuality _quality;
    SkillType _type;
    int _level;
    unsigned encoding;
};

class AttackEnhance : public Skill {
public:
    AttackEnhance() : Skill{PHYSCAL_ATTACK, NORMAL, ATTACK_ENHANCE}, attack(2) {}
    void levelUpgrade() {
        Skill::levelUpgrade();
        attack = std::pow(2, _level);
    }

protected:
    int attack;
};

struct AttackHitEvent {
    // 干扰概率
    float disturb_rate;
    int fire_gain;
};

class AttackFire : public Skill {
public:
    AttackFire();
    void levelUpgrade() {
        Skill::levelUpgrade();
        fire_num = std::pow(2, _level);
    }

protected:
    int fire_num;
    float possibility;
};

class AvoidEnhance : public Skill {
public:
    AvoidEnhance() : Skill{AVOID_ATTACK, NORMAL, AVOID_ENHANCE}, avoid(2) {}
    void levelUpgrade() {
        Skill::levelUpgrade();
        avoid = std::pow(2, _level);
    }

protected:
    int avoid;
};

class Pet : public Actor {
public:
    Pet(const std::string &name, int hp, int attack) : Actor(name), health_point(hp), _attack(attack) {}
    int &healthPoint() { return health_point; }
    int &attack() { return _attack; }

protected:
    int health_point;
    int _attack;
};

enum HeroType { SHADOW_FIEND, EMBER_SPIRIT, PUDGE };

bool rollDice(float possibility);
class Hero : public Actor {
public:
    struct HeroProperty {
        int _attack;
        // avoid percent 0~99;
        int _avoidance;
        // attck per second;
        int _attack_freq;
        int health_point;
    };
    Hero(const std::string &name, HeroType type, const HeroProperty &prop)
        : Actor(name), _level(1), _type(type), _property(prop) {}
    HeroType type() const { return _type; }
    HeroProperty &property() { return _property; }
    int getSkillLevel(SkillType skill_type);
    void addSkill(SkillType skill_type);
    void endLife();

protected:
    HeroProperty _property;
    int _level;
    std::unordered_map<SkillType, std::shared_ptr<Skill>> skills;
    std::unordered_map<SkillCategory, int> category_level;
    HeroType _type;
};

class ShadowFiend : public Hero {
public:
    ShadowFiend() : Hero("shadow fiend", SHADOW_FIEND, HeroProperty{25, 5, 2, 1000}) {}
};

class EmberSpirit : public Hero {
public:
    EmberSpirit() : Hero("ember sprit", EMBER_SPIRIT, HeroProperty{25, 5, 2, 1000}) {}
};

class Pudge : public Hero {
public:
    Pudge() : Hero("pudge", PUDGE, HeroProperty{25, 5, 2, 1000}) {}
};

class HeroLibrary {
public:
    static HeroLibrary &instance() {
        static HeroLibrary lib;
        return lib;
    }
    void registerHero(HeroType type, std::function<std::shared_ptr<Hero>()> func) { hero_ctors[type] = func; }
    std::shared_ptr<Hero> createHero(HeroType type) { return hero_ctors[type](); }

private:
    HeroLibrary();
    std::unordered_map<HeroType, std::function<std::shared_ptr<Hero>()>> hero_ctors;
};

class Player;

struct CardPorperty {
    int max_level;
    int card_num;
    int gold;
    std::function<std::shared_ptr<Skill>()> ctor;
};

class SkillCardPool {
public:
    using SkillIterator = std::list<std::shared_ptr<Skill>>::iterator;
    static SkillCardPool &instance() {
        static SkillCardPool pool;
        return pool;
    }
    const CardPorperty &skillCardProperty(SkillType type) const { return skill_prop[type]; }
    std::shared_ptr<Skill> getSkill(SkillType type);
    std::vector<SkillType> fetchSkill(Player *player);

private:
    SkillCardPool();
    void registerSkillCard(SkillType type, const CardPorperty &prop) {
        skill_prop[type] = prop;
        card_inventory[type] = prop.card_num;
    }
    std::vector<CardPorperty> skill_prop;
    std::vector<int> card_inventory;
    std::list<std::shared_ptr<Skill>> skill_pool;
    std::mutex skill_pool_mutex;
};

// below is the new implement

#endif