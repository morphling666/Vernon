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

SkillCardPool::SkillCardPool() : skill_prop(END_OF_SKILL), card_inventory(END_OF_SKILL) {
    registerSkillCard(ATTACK_ENHANCE, CardPorperty{5, 10, 100, []() { return std::make_shared<AttackEnhance>(); }});
    registerSkillCard(AVOID_ENHANCE, CardPorperty{5, 10, 100, []() { return std::make_shared<AvoidEnhance>(); }});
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
    // distribution in range [1, 6]
    for (int i = 0; i < player->cardSlotNum();) {
        SkillType type = static_cast<SkillType>(dist(rng));
        if (player->getSkillLevel(type) < skill_prop[type].max_level && card_inventory[type] > 0) {
            skills.emplace_back(type);
            ++i;
        }
    }
    return skills;
}
