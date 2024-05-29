#include "player.h"
#include <random>

void Hero::addSkill(SkillType skill_type) {
    if (skills.count(skill_type)) {
        skills[skill_type]->levelUpgrade();
        SkillCardPool::instance().getSkill(skill_type);
    } else {
        skills[skill_type] = SkillCardPool::instance().getSkill(skill_type);
    }
}

int Hero::getSkillLevel(SkillType skill_type) {
    if (skills.count(skill_type)) {
        return skills[skill_type]->level();
    }
    return 0;
}

void Hero::endLife() {}

HeroLibrary::HeroLibrary() {
    registerHero(SHADOW_FIEND, []() { return std::make_shared<ShadowFiend>(); });
    registerHero(EMBER_SPIRIT, []() { return std::make_shared<EmberSpirit>(); });
    registerHero(PUDGE, []() { return std::make_shared<Pudge>(); });
}

bool rollDice(float possibility) {
    std::random_device dev;
    std::mt19937 rng(dev());
    std::uniform_int_distribution<std::mt19937::result_type> dist(0, 100);
    int number = dist(rng);
    return (number < possibility * 100);
}

AttackFire::AttackFire() : Skill{PHYSCAL_ATTACK, NORMAL, ATTACK_ENHANCE}, fire_num(2), possibility(0.3) {
    addEventHandler<AttackHitEvent>([this](const AttackHitEvent &event) {
        std::random_device dev;
        std::mt19937 rng(dev());
        std::uniform_int_distribution<std::mt19937::result_type> dist(0, 100);
        // distribution in range [1, 6]
        int number = dist(rng);
        if (number < possibility * 100) {
            int disturb = dist(rng);
            // if not disturbed, gain
            if (disturb > event.disturb_rate * 100) {
                // event.result.fire_gain = fire_num;
            }
        }
    });
}

SkillCardPool::SkillCardPool() : skill_prop(END_OF_SKILL), card_inventory(END_OF_SKILL) {
    registerSkillCard(ATTACK_ENHANCE, CardPorperty{5, 10, 100, []() { return std::make_shared<AttackEnhance>(); }});
    registerSkillCard(AVOID_ENHANCE, CardPorperty{5, 10, 100, []() { return std::make_shared<AvoidEnhance>(); }});
    registerSkillCard(ATTACK_FIRE, CardPorperty{5, 10, 100, []() { return std::make_shared<AttackFire>(); }});
}

std::shared_ptr<Skill> SkillCardPool::getSkill(SkillType type) {
    std::unique_lock<std::mutex> lock(skill_pool_mutex);
    --card_inventory[type];
    return skill_prop[type].ctor();
}

std::vector<SkillType> SkillCardPool::fetchSkill(Player *player) {
    std::unique_lock<std::mutex> lock(skill_pool_mutex);
    std::vector<SkillType> skills;
    std::random_device dev;
    std::mt19937 rng(dev());
    std::uniform_int_distribution<std::mt19937::result_type> dist(0, END_OF_SKILL - 1);
    std::unordered_set<int> skill_type_set;
    // distribution in range [1, 6]
    for (int i = 0; i < player->cardSlotNum();) {
        SkillType type = static_cast<SkillType>(dist(rng));
        if (player->getSkillLevel(type) < skill_prop[type].max_level && card_inventory[type] > 0) {
            if (!skill_type_set.count(type)) {
                skill_type_set.insert(type);
                skills.emplace_back(type);
                ++i;
            }
        }
    }
    return skills;
}

// below are new implement
