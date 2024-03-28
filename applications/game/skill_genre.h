#ifndef SKILL_GENRE_H
#define SKILL_GENRE_H

#include <functional>
#include <string>
#include <unordered_map>

enum class SkillGenreType {
    ATTACK,
    AVOID,
    RESTORE,
    SHIELD,
    ANGER,
    FROST,
    GUARD,
    POISON,
    STRENGTH,
    CRITICAL_HIT,
    ARCANE,
    PENETRATE,
    END_OF_GENRE
};

struct SkillGenre {
    SkillGenreType type;
    std::string description;
};

// 普攻流
struct AttackGenre : public SkillGenre {
    AttackGenre() {
        type = SkillGenreType::ATTACK;
        description = "attack enhance and attack speed enhance";
    }
};

// 闪避流
struct AvoidGenre : public SkillGenre {
    AvoidGenre() {
        type = SkillGenreType::AVOID;
        description = "hurt mitigation and avoidance enhance";
    }
};

// 回复流
struct RestoreGenre : public SkillGenre {
    RestoreGenre() {
        type = SkillGenreType::RESTORE;
        description = "health reveal and reveal enhance";
    }
};

// 护盾流
struct ShieldGenre : public SkillGenre {
    ShieldGenre() {
        type = SkillGenreType::SHIELD;
        description = "health reveal and reveal enhance";
    }
};

// 怒火流
struct AngerGenre : public SkillGenre {
    AngerGenre() {
        type = SkillGenreType::ANGER;
        description = "health reveal and reveal enhance";
    }
};

// 寒霜流
struct FrostGenre : public SkillGenre {
    FrostGenre() {
        type = SkillGenreType::FROST;
        description = "health reveal and reveal enhance";
    }
};

// 守卫流
struct GuardGenre : public SkillGenre {
    GuardGenre() {
        type = SkillGenreType::GUARD;
        description = "health reveal and reveal enhance";
    }
};

// 中毒流
struct PoisonGenre : public SkillGenre {
    PoisonGenre() {
        type = SkillGenreType::POISON;
        description = "health reveal and reveal enhance";
    }
};

// 生命流
struct StrengthGenre : public SkillGenre {
    StrengthGenre() {
        type = SkillGenreType::STRENGTH;
        description = "health reveal and reveal enhance";
    }
};

// 暴击流
struct CriticalHitGenre : public SkillGenre {
    CriticalHitGenre() {
        type = SkillGenreType::CRITICAL_HIT;
        description = "health reveal and reveal enhance";
    }
};

// 大招流
struct ArcaneGenre : public SkillGenre {
    ArcaneGenre() {
        type = SkillGenreType::ARCANE;
        description = "health reveal and reveal enhance";
    }
};

// 易伤流
struct PenetrateGenre : public SkillGenre {
    PenetrateGenre() {
        type = SkillGenreType::PENETRATE;
        description = "health reveal and reveal enhance";
    }
};

class SkillGenreLibrary {
public:
    static SkillGenreLibrary &instance() {
        static SkillGenreLibrary factory;
        return factory;
    }
    void registerSkillGenre(SkillGenreType type, std::function<std::shared_ptr<SkillGenre>()> ctor);
    template <typename T> std::shared_ptr<T> createSkillGenre(SkillGenreType type) {
        if (ctors.count(type)) {
            return std::dynamic_pointer_cast<T>(ctors[type]());
        }
        return nullptr;
    }
    template <typename Func> void forEach(Func &&func) {
        for (auto it = ctors.begin(); it != ctors.end(); ++it) {
            std::forward<Func>(func)(it->first);
        }
    }

private:
    SkillGenreLibrary();
    std::unordered_map<SkillGenreType, std::function<std::shared_ptr<SkillGenre>()>> ctors;
};

#endif