#ifndef ENV_H
#define ENV_H

#include <string>
#include <memory>

namespace Vernon {
namespace ECS {
class EntityManager;
}

extern std::string vernon_base_dir;

struct VernonTimer {
    static double getSceneRunningTime();
    static void sceneStartup();
    static double scene_current_time;
    static double scene_startup_time;
};

class World {
public:
    static void createWorld(const std::string &name);
    static void makeCurrentWorld(const std::string &name);
    static World *currentWorld();
    ECS::EntityManager *manager();
    std::string name() const { return _name; }

protected:
    World(const std::string &name);
    std::unique_ptr<ECS::EntityManager> _manager;
    std::string _name;
};

struct PropertyTag {
    static std::string property_tags[8];
};

} // namespace Vernon

#endif
