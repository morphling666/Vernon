#include "player.h"

float interest = 0.1;
int base_revenue = 300;

void Player::pickHero(HeroType type) {
    _hero = HeroLibrary::instance().createHero(type);
    _pet = std::make_shared<Pet>("chick", 50, 2);
}

bool Player::pickSill(SkillType skill_type) {
    int skill_gold = SkillCardPool::instance().skillCardProperty(skill_type).gold;
    if (skill_gold <= _gold) {
        _gold -= skill_gold;
        _hero->addSkill(skill_type);
        return true;
    }
    return false;
}

void Player::roundEnd(bool is_fail, int hurt) {
    _gold = _gold * (interest + 1) + base_revenue;
    if (is_fail) {
        _pet->healthPoint() -= hurt;
    }
}

int Player::getSkillLevel(SkillType skill_type) { return _hero->getSkillLevel(skill_type); }

void Player::tick(const utils::Tick &t) {}