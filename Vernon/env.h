#ifndef VERNON_ENV_H
#define VERNON_ENV_H

#include "macro.h"
#include <memory>
#include <string>

namespace vernon {
namespace ecs {
class EntityManager;
}

// clang-format off

#ifndef PROJECT_DIR
inline std::string vernon_base_dir = "";
#else
inline std::string vernon_base_dir = VERNON_STRINGIFY(PROJECT_DIR/);
#endif

// clang-format on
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
    ecs::EntityManager *manager();
    std::string name() const { return _name; }

protected:
    World(const std::string &name);
    std::unique_ptr<ecs::EntityManager> _manager;
    std::string _name;
};

struct PropertyTag {
    static std::string property_tags[8];
};

} // namespace vernon

#endif
