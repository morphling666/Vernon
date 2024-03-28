#include "skill_genre.h"

SkillGenreLibrary::SkillGenreLibrary() {
    registerSkillGenre(SkillGenreType::ATTACK, []() { return std::make_shared<AttackGenre>(); });
    registerSkillGenre(SkillGenreType::AVOID, []() { return std::make_shared<AvoidGenre>(); });
    registerSkillGenre(SkillGenreType::RESTORE, []() { return std::make_shared<RestoreGenre>(); });
    registerSkillGenre(SkillGenreType::SHIELD, []() { return std::make_shared<ShieldGenre>(); });
    registerSkillGenre(SkillGenreType::ANGER, []() { return std::make_shared<AngerGenre>(); });
    registerSkillGenre(SkillGenreType::FROST, []() { return std::make_shared<FrostGenre>(); });
    registerSkillGenre(SkillGenreType::GUARD, []() { return std::make_shared<GuardGenre>(); });
    registerSkillGenre(SkillGenreType::POISON, []() { return std::make_shared<PoisonGenre>(); });
    registerSkillGenre(SkillGenreType::STRENGTH, []() { return std::make_shared<StrengthGenre>(); });
    registerSkillGenre(SkillGenreType::CRITICAL_HIT, []() { return std::make_shared<CriticalHitGenre>(); });
    registerSkillGenre(SkillGenreType::ARCANE, []() { return std::make_shared<ArcaneGenre>(); });
    registerSkillGenre(SkillGenreType::PENETRATE, []() { return std::make_shared<PenetrateGenre>(); });
}

void SkillGenreLibrary::registerSkillGenre(SkillGenreType type, std::function<std::shared_ptr<SkillGenre>()> ctor) {
    ctors[type] = ctor;
}